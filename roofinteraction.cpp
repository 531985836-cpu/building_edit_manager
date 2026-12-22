#include "roofinteraction.h"

#include "roofmodelpipeline.h"
#include "ui_roofedit.h"

#include <qgisinterface.h>
#include <qgscoordinatetransform.h>
#include <qgsexception.h>
#include <qgsgeometryengine.h>
#include <qgsmapcanvas.h>
#include <qgsmapmouseevent.h>
#include <qgsmaptopixel.h>
#include <qgsmessagebar.h>
#include <qgsrubberband.h>

#include <QApplication>
#include <QHash>
#include <QKeyEvent>
#include <QKeySequence>
#include <QMouseEvent>
#include <QSet>
#include <QSignalBlocker>
#include <QWheelEvent>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <utility>
#include <vector>

namespace
{
  using RoofType = RoofModelSettings::Type;
  using GableSideWidths = BuildingRoof::GableSideWidths;

  QgsGeometry polygonalPart( QgsGeometry geometry )
  {
    if ( geometry.type() == Qgis::GeometryType::Unknown )
      geometry.convertGeometryCollectionToSubclass( Qgis::GeometryType::Polygon );
    if ( geometry.type() != Qgis::GeometryType::Polygon || geometry.isEmpty() )
      return {};
    if ( !geometry.isMultipart() )
      return QgsGeometry::fromMultiPolygonXY( { geometry.asPolygon() } );
    return QgsGeometry::fromMultiPolygonXY( geometry.asMultiPolygon() );
  }

  QString geometryValue( const QgsGeometry &geometry )
  {
    return QString::fromLatin1( geometry.asWkb().toBase64() );
  }

  QVariantMap regionValue( const QgsGeometry &geometry, double altitude )
  {
    return { { QStringLiteral( "wkb" ), geometryValue( geometry ) },
             { QStringLiteral( "height" ), altitude } };
  }

  QgsGeometry geometryFromValue( const QString &value )
  {
    QgsGeometry geometry;
    geometry.fromWkb( QByteArray::fromBase64( value.toLatin1() ) );
    return geometry;
  }

  QgsGeometry storedGeometry( const QVariantMap &region, const QString &key )
  {
    return geometryFromValue( region.value( key ).toString() );
  }

  QgsGeometry regionGeometry( const QVariantMap &region )
  {
    return storedGeometry( region, QStringLiteral( "wkb" ) );
  }

  bool sameRegionGeometry( const QgsGeometry &a, const QgsGeometry &b )
  {
    return a.boundingBox() == b.boundingBox() && a.isGeosEqual( b );
  }

  std::optional<QgsGeometry> uncoveredRegion( QgsGeometry area, const QVariantList &regions )
  {
    for ( const QVariant &region : regions )
    {
      if ( area.isEmpty() )
        break;
      const QgsGeometry covered = regionGeometry( region.toMap() );
      if ( covered.isEmpty() || !area.boundingBox().intersects( covered.boundingBox() ) )
        continue;
      QgsGeometry difference = area.difference( covered );
      if ( difference.isNull() )
        return std::nullopt;
      area = polygonalPart( std::move( difference ) );
    }
    return area;
  }

  bool isRemainder( const QVariantMap &region )
  {
    return region.value( QStringLiteral( "remainder" ) ).toBool();
  }

  bool isRoofOpening( const QVariantMap &region )
  {
    return region.value( QStringLiteral( "roof_opening" ) ).toBool();
  }

  void preserveRoofSupport( QVariantMap &region )
  {
    const QVariant outline = region.value( QStringLiteral( "wkb" ) );
    if ( region.contains( QStringLiteral( "ridge" ) ) && !region.contains( QStringLiteral( "ridge_support" ) ) )
      region.insert( QStringLiteral( "ridge_support" ), outline );
    if ( region.contains( QStringLiteral( "frustum_top" ) ) && !region.contains( QStringLiteral( "frustum_support" ) ) )
      region.insert( QStringLiteral( "frustum_support" ), outline );
  }

  bool isWholeRegion( const QgsGeometry &footprint, const QVariantMap &region )
  {
    if ( isRemainder( region ) || isRoofOpening( region ) )
      return false;
    const QgsGeometry outline = regionGeometry( region );
    return footprint.boundingBox() == outline.boundingBox() && footprint.isGeosEqual( outline );
  }

  std::optional<QgsGeometry> remainingRoofArea( const QgsGeometry &footprint, const QVariantList &regions )
  {
    QVariantList drawn;
    for ( const QVariant &value : regions )
    {
      const QVariantMap region = value.toMap();
      if ( !isRemainder( region ) && !isWholeRegion( footprint, region ) )
        drawn.append( value );
    }
    return uncoveredRegion( footprint, drawn );
  }

  void updateRemainder( const QgsGeometry &footprint, QVariantList &regions )
  {
    for ( QVariant &value : regions )
    {
      QVariantMap region = value.toMap();
      if ( !isRemainder( region ) )
        continue;
      const auto remaining = remainingRoofArea( footprint, regions );
      const QgsGeometry previous = regionGeometry( region );
      if ( remaining && previous.asWkb() != remaining->asWkb() && !previous.isGeosEqual( *remaining ) )
      {
        if ( !previous.isEmpty() )
          preserveRoofSupport( region );
        region.insert( QStringLiteral( "wkb" ), geometryValue( *remaining ) );
        value = std::move( region );
      }
      break;
    }
  }

  bool isPartition( const QVariant &value )
  {
    return value.toMap().value( QStringLiteral( "partition" ) ).toBool();
  }

  void clearRoofShape( QVariantMap &region )
  {
    for ( const QString &key : { QStringLiteral( "ridge" ), QStringLiteral( "ridge_lift" ), QStringLiteral( "ridge_type" ),
                                 QStringLiteral( "ridge_support" ), QStringLiteral( "fitted_gable" ), QStringLiteral( "gable_widths" ),
                                 QStringLiteral( "frustum_top" ), QStringLiteral( "frustum_lift" ), QStringLiteral( "frustum_support" ) } )
      region.remove( key );
  }

  QVariantMap withRidge( QVariantMap region, const QgsPolylineXY &vertices, double lift )
  {
    clearRoofShape( region );
    region.insert( QStringLiteral( "ridge" ), geometryValue( QgsGeometry::fromPolylineXY( vertices ) ) );
    region.insert( QStringLiteral( "ridge_lift" ), lift );
    return region;
  }

  bool validGableWidths( const GableSideWidths &widths, double minimum = 0.0 )
  {
    return std::isfinite( widths[0] ) && std::isfinite( widths[1] ) && std::min( widths[0], widths[1] ) > minimum;
  }

  GableSideWidths storedGableWidths( const QVariantMap &region )
  {
    const QVariantList values = region.value( QStringLiteral( "gable_widths" ) ).toList();
    if ( values.size() != 2 )
      return {};
    return { values[0].toDouble(), values[1].toDouble() };
  }

  RoofType storedRidgeType( const QVariantMap &region )
  {
    const auto type = RoofModelSettings::typeFromId( region.value( QStringLiteral( "ridge_type" ) ).toString() );
    return type == RoofType::None && region.value( QStringLiteral( "fitted_gable" ) ).toBool() ? RoofType::Gabled : type;
  }

  QgsGeometry boundaryOf( const QgsGeometry &geometry )
  {
    return QgsGeometry( geometry.constGet()->boundary() );
  }

  double cross( const QgsPointXY &a, const QgsPointXY &b, const QgsPointXY &c )
  {
    return ( b.x() - a.x() ) * ( c.y() - a.y() ) - ( b.y() - a.y() ) * ( c.x() - a.x() );
  }

  double geometryTolerance( const QgsGeometry &geometry )
  {
    const QgsRectangle extent = geometry.boundingBox();
    return std::max( 1e-9, std::hypot( extent.width(), extent.height() ) * 1e-9 );
  }

  double areaTolerance( const QgsGeometry &geometry )
  {
    const double tolerance = geometryTolerance( geometry );
    return std::max( tolerance * tolerance, geometry.area() * 1e-9 );
  }

  QgsGeometry regionInteriorRing( const QgsGeometry &region, const QgsVertexId &vertex )
  {
    if ( vertex.ring <= 0 )
      return {};
    const QgsPolygonXY part = region.isMultipart() ? region.asMultiPolygon().at( vertex.part ) : region.asPolygon();
    return QgsGeometry::fromPolygonXY( { part.at( vertex.ring ) } );
  }

  QgsGeometry repairEditedRegion( const QgsGeometry &edited, const QgsGeometry &original, double minimumArea )
  {
    QgsGeometry repaired;
    try
    {
      // Treat the existing shells as filled areas and the interior rings as cutouts,
      // including when a cutout now crosses a shell edge.
      repaired = polygonalPart( edited.makeValid( Qgis::MakeValidMethod::Structure ) );
    }
    catch ( const QgsNotSupportedException & )
    {
      return {};
    }
    QVector<QgsGeometry> retained;
    for ( const QgsGeometry &part : repaired.asGeometryCollection() )
    {
      if ( part.area() > minimumArea && original.intersection( part ).area() > minimumArea )
        retained.append( part );
    }
    return polygonalPart( QgsGeometry::collectGeometry( retained ) );
  }

  RoofType ridgeTypeForGeometry( const QgsGeometry &outline, const QgsPolylineXY &ridge )
  {
    if ( ridge.size() == 3 )
      return RoofType::BrokenGabled;
    const QgsGeometry boundary = boundaryOf( outline );
    const double tolerance = geometryTolerance( outline );
    if ( boundary.distance( QgsGeometry::fromPointXY( ridge.first() ) ) <= tolerance
         && boundary.distance( QgsGeometry::fromPointXY( ridge.last() ) ) <= tolerance )
      return RoofType::Gabled;
    return RoofType::Hipped;
  }

  QgsGeometry ridgeComponent( const QgsGeometry &outline, const QgsPolylineXY &ridge )
  {
    if ( ridge.size() < 2 )
      return {};
    const double tolerance = geometryTolerance( outline );
    for ( const QgsGeometry &part : outline.asGeometryCollection() )
    {
      if ( part.distance( QgsGeometry::fromPointXY( ridge.first() ) ) <= tolerance
           && part.distance( QgsGeometry::fromPointXY( ridge.last() ) ) <= tolerance )
        return part;
    }
    return {};
  }

  struct RoofFacet
  {
    QgsGeometry geometry;
    QgsPointXY origin;
    double height = 0.0;
    double gradientX = 0.0;
    double gradientY = 0.0;

    double heightAt( const QgsPointXY &point ) const
    {
      return height + gradientX * ( point.x() - origin.x() ) + gradientY * ( point.y() - origin.y() );
    }
  };

  struct RoofPatch
  {
    QgsGeometry geometry;
    QgsGeometry boundary;
    double height;
    QVector<RoofFacet> facets;
    QgsGeometry slopedArea;
    QVector<QPair<QgsPoint, QgsPoint>> slopeLines;
  };

  void appendTriangle( BuildingRoof::Mesh &mesh, const QgsPoint &a, const QgsPoint &b, const QgsPoint &c )
  {
    const int offset = mesh.vertices.size();
    mesh.vertices << a << b << c;
    mesh.indices << offset << offset + 1 << offset + 2;
  }

  bool appendSurface( BuildingRoof::Mesh &mesh, const QgsGeometry &geometry, bool up,
                      const std::function<double( const QgsPointXY & )> &heightAt )
  {
    for ( const QgsGeometry &part : geometry.asGeometryCollection() )
    {
      // Work near the origin so projected coordinates do not introduce
      // cancellation when comparing the area of a narrow clipped part.
      const QgsPointXY origin( part.vertexAt( 0 ) );
      QgsGeometry local = part;
      if ( local.translate( -origin.x(), -origin.y() ) != Qgis::GeometryOperationResult::Success )
        return false;
      const QgsGeometry triangles = local.constrainedDelaunayTriangulation();
      double triangulatedArea = 0.0;
      for ( const QgsGeometry &triangle : triangles.asGeometryCollection() )
      {
        const QgsPolygonXY polygon = triangle.asPolygon();
        if ( polygon.isEmpty() || polygon.first().size() != 4 )
          continue;
        const QgsPolylineXY &ring = polygon.first();
        const double signedArea = cross( ring[0], ring[1], ring[2] );
        if ( !std::isfinite( signedArea ) || signedArea == 0.0 )
          continue;
        triangulatedArea += 0.5 * std::abs( signedArea );
        const auto lift = [&heightAt, &origin]( const QgsPointXY &p ) {
          const QgsPointXY point( p.x() + origin.x(), p.y() + origin.y() );
          return QgsPoint( point.x(), point.y(), heightAt( point ) );
        };
        const QgsPoint a = lift( ring[0] );
        const QgsPoint b = lift( ring[1] );
        const QgsPoint c = lift( ring[2] );
        if ( ( signedArea > 0.0 ) == up )
          appendTriangle( mesh, a, b, c );
        else
          appendTriangle( mesh, a, c, b );
      }
      const auto bounds = local.boundingBox();
      const double extent = std::max( bounds.width(), bounds.height() );
      // Near-collinear rings have error tied to coordinate scale, even when
      // their area is close to zero.
      const double roundoff = 32.0 * std::numeric_limits<double>::epsilon() * extent * extent * local.constGet()->nCoordinates();
      if ( triangulatedArea <= 0.0 || std::abs( triangulatedArea - local.area() ) > std::max( areaTolerance( local ), roundoff ) )
        return false;
    }
    return !geometry.isEmpty();
  }

  double segmentParameter( const QgsPointXY &a, const QgsPointXY &b, const QgsPointXY &point )
  {
    const double dx = b.x() - a.x(), dy = b.y() - a.y();
    return std::clamp( ( ( point.x() - a.x() ) * dx + ( point.y() - a.y() ) * dy ) / ( dx * dx + dy * dy ), 0.0, 1.0 );
  }

  QgsPointXY interpolate( const QgsPointXY &a, const QgsPointXY &b, double t )
  {
    return QgsPointXY( a.x() + t * ( b.x() - a.x() ), a.y() + t * ( b.y() - a.y() ) );
  }

  QgsGeometry movedSharedEdges( QgsGeometry seam, const QgsPointXY &from, const QgsPointXY &to, double tolerance,
                                QgsMultiPointXY &endpoints )
  {
    if ( seam.type() == Qgis::GeometryType::Unknown )
      seam.convertGeometryCollectionToSubclass( Qgis::GeometryType::Line );
    if ( seam.type() != Qgis::GeometryType::Line )
      return {};
    const auto lines = seam.isMultipart() ? seam.asMultiPolyline() : QgsMultiPolylineXY{ seam.asPolyline() };
    QgsMultiPolylineXY moved;
    for ( const auto &line : lines )
      for ( int i = 1; i < line.size(); ++i )
      {
        const QgsPointXY &a = line[i - 1], &b = line[i];
        if ( a.distance( b ) <= tolerance || interpolate( a, b, segmentParameter( a, b, from ) ).distance( from ) > tolerance )
          continue;
        QgsPolylineXY edge;
        if ( a.distance( from ) > tolerance )
        {
          edge.append( a );
          endpoints.append( a );
        }
        edge.append( to );
        if ( b.distance( from ) > tolerance )
        {
          edge.append( b );
          endpoints.append( b );
        }
        moved.append( edge );
      }
    return moved.isEmpty() ? QgsGeometry() : QgsGeometry::fromMultiPolylineXY( moved );
  }

  struct GableEave
  {
    double width = 0.0;
    double score = 0.0;
    QgsPointXY direction;
  };

  std::array<GableEave, 2> gableEaves( const QgsGeometry &component, const QgsPolylineXY &ridge )
  {
    const QgsPointXY &a = ridge.first(), &b = ridge.last();
    const double length = a.distance( b );
    const QgsPolylineXY exterior = component.asPolygon().first();
    std::array<GableEave, 2> eaves;
    std::array<QVector<GableEave>, 2> candidates;
    std::array<double, 2> farthest{};
    for ( const QgsPointXY &point : exterior )
    {
      const double distance = cross( a, b, point ) / length;
      const int side = distance > 0.0;
      farthest[side] = std::max( farthest[side], std::abs( distance ) );
    }
    for ( int index = 1; index < exterior.size(); ++index )
    {
      const QgsPointXY &p = exterior[index - 1], &q = exterior[index];
      const double pDistance = cross( a, b, p ) / length;
      const double qDistance = cross( a, b, q ) / length;
      const double edgeLength = p.distance( q );
      const double width = std::abs( ( pDistance + qDistance ) * 0.5 );
      const int side = pDistance > 0.0;
      if ( edgeLength <= 0.0 || farthest[side] <= 0.0 || side != ( qDistance > 0.0 ) || width < 0.45 * farthest[side]
           || std::abs( pDistance - qDistance ) > 0.12 * edgeLength )
        continue;
      const double score = edgeLength * std::sqrt( width / farthest[side] );
      candidates[side].append( { width, score, QgsPointXY( ( q.x() - p.x() ) / edgeLength, ( q.y() - p.y() ) / edgeLength ) } );
    }
    for ( int side : { 0, 1 } )
    {
      eaves[side].width = farthest[side];
      const double offsetTolerance = farthest[side] * 0.005;
      for ( GableEave candidate : candidates[side] )
      {
        // A cutout can interrupt a single main eave. Count its collinear pieces together.
        double support = 0.0;
        for ( const GableEave &other : candidates[side] )
        {
          const double angle = candidate.direction.x() * other.direction.y() - candidate.direction.y() * other.direction.x();
          if ( std::abs( angle ) < 0.01 && std::abs( candidate.width - other.width ) <= offsetTolerance )
            support += other.score;
        }
        if ( support > eaves[side].score )
        {
          candidate.score = support;
          eaves[side] = candidate;
        }
      }
    }
    return eaves;
  }

  GableSideWidths gableWidths( const QgsGeometry &component, const QgsPolylineXY &ridge, const GableSideWidths &fitted )
  {
    if ( validGableWidths( fitted, geometryTolerance( component ) ) )
      return fitted;
    const auto eaves = gableEaves( component, ridge );
    return { eaves[0].width, eaves[1].width };
  }

  GableSideWidths movedGableWidths( const QgsPolylineXY &previous, const QgsPolylineXY &ridge, const GableSideWidths &widths )
  {
    if ( !validGableWidths( widths ) )
      return {};
    const QgsPointXY center = interpolate( previous.first(), previous.last(), 0.5 );
    const double length = previous.first().distance( previous.last() );
    const double nx = ( previous.first().y() - previous.last().y() ) / length;
    const double ny = ( previous.last().x() - previous.first().x() ) / length;
    const QgsPointXY left( center.x() - widths[0] * nx, center.y() - widths[0] * ny );
    const QgsPointXY right( center.x() + widths[1] * nx, center.y() + widths[1] * ny );
    const double newLength = ridge.first().distance( ridge.last() );
    const double leftDistance = cross( ridge.first(), ridge.last(), left ) / newLength;
    const double rightDistance = cross( ridge.first(), ridge.last(), right ) / newLength;
    const GableSideWidths moved = leftDistance < rightDistance ? GableSideWidths{ -leftDistance, rightDistance }
                                                               : GableSideWidths{ -rightDistance, leftDistance };
    return validGableWidths( moved ) ? moved : GableSideWidths{};
  }

  QgsPolylineXY clipRidgeAxis( const QgsGeometry &component, const QgsPolylineXY &ridge )
  {
    const QgsPointXY &a = ridge.first(), &b = ridge.last();
    const double length = a.distance( b );
    if ( length <= geometryTolerance( component ) )
      return {};
    const QgsRectangle bounds = component.boundingBox();
    const double reach = 2.0 * std::hypot( bounds.width(), bounds.height() ) / length;
    const QgsGeometry axis = QgsGeometry::fromPolylineXY( { interpolate( a, b, -reach ), interpolate( a, b, reach ) } );
    const QgsGeometry clipped = axis.intersection( component );
    double first = std::numeric_limits<double>::max(), last = -first;
    auto points = clipped.vertices();
    while ( points.hasNext() )
    {
      const QgsPointXY point( points.next() );
      const double t = ( ( point.x() - a.x() ) * ( b.x() - a.x() )
                         + ( point.y() - a.y() ) * ( b.y() - a.y() ) ) / ( length * length );
      first = std::min( first, t );
      last = std::max( last, t );
    }
    if ( ( last - first ) * length <= geometryTolerance( component ) )
      return {};
    return { interpolate( a, b, first ), interpolate( a, b, last ) };
  }

  std::optional<QgsPointXY> parallelEaveDirection( const std::array<GableEave, 2> &eaves )
  {
    const QgsPointXY &first = eaves[0].direction, &second = eaves[1].direction;
    if ( eaves[0].score == 0.0 || eaves[1].score == 0.0
         || std::abs( first.x() * second.y() - first.y() * second.x() ) > 1e-4 )
      return std::nullopt;
    return first;
  }

  QgsPolylineXY alignRidgeToEaves( const QgsGeometry &component, const QgsPolylineXY &ridge )
  {
    const auto direction = parallelEaveDirection( gableEaves( component, ridge ) );
    if ( !direction )
      return ridge;
    const QgsPointXY &axis = *direction;
    const QgsPointXY center = interpolate( ridge.first(), ridge.last(), 0.5 );
    const double dot = ( ridge.last().x() - ridge.first().x() ) * axis.x() + ( ridge.last().y() - ridge.first().y() ) * axis.y();
    const double length = std::copysign( ridge.first().distance( ridge.last() ) * 0.5, dot );
    const auto aligned = clipRidgeAxis( component, { QgsPointXY( center.x() - length * axis.x(), center.y() - length * axis.y() ),
                                                       QgsPointXY( center.x() + length * axis.x(), center.y() + length * axis.y() ) } );
    return aligned.isEmpty() ? ridge : aligned;
  }

  struct ProfileSample
  {
    double fraction;
    double z;
    int side;
  };

  bool fitRoofProfile( const QVector<ProfileSample> &profile, const std::array<int, 2> &count,
                       double &eave, double &rise, double *score = nullptr )
  {
    if ( std::min( count[0], count[1] ) < 6 )
      return false;
    double base = eave, lift = rise;
    const double robustLimit = std::max( 0.15, rise * 0.10 );
    for ( int iteration = 0; iteration < 5; ++iteration )
    {
      double w = 0.0, x = 0.0, y = 0.0, xx = 0.0, xy = 0.0;
      for ( const auto &[fraction, z, side] : std::as_const( profile ) )
      {
        const double residual = std::abs( z - base - lift * fraction );
        const double weight = robustLimit / ( std::max( robustLimit, residual ) * count[side] );
        w += weight;
        x += weight * fraction;
        y += weight * z;
        xx += weight * fraction * fraction;
        xy += weight * fraction * z;
      }
      const double spread = xx - x * x / w;
      if ( spread <= w * 0.005 )
        return false;
      lift = ( xy - x * y / w ) / spread;
      base = ( y - lift * x ) / w;
    }
    if ( !std::isfinite( base ) || !std::isfinite( lift ) || lift <= 0.05 )
      return false;
    if ( score )
    {
      *score = 0.0;
      for ( const auto &[fraction, z, side] : std::as_const( profile ) )
      {
        const double residual = std::abs( z - base - lift * fraction );
        const double loss = residual <= robustLimit ? residual * residual : robustLimit * ( 2.0 * residual - robustLimit );
        *score += loss / count[side];
      }
    }
    eave = base;
    rise = lift;
    return true;
  }

  // Fit one common eave height and one rise after choosing the two main eave positions.
  bool fitGableHeights( const QgsGeometry &component, const QgsPolylineXY &ridge,
                        const QVector<BuildingRoof::RoofSample> &samples, double &eave, double &rise,
                        double *score = nullptr, const GableSideWidths &fitted = {} )
  {
    const auto widths = gableWidths( component, ridge, fitted );
    if ( !validGableWidths( widths, geometryTolerance( component ) ) )
      return false;
    const auto &a = ridge.first();
    const auto &b = ridge.last();
    const double length = a.distance( b );
    QVector<ProfileSample> profile;
    profile.reserve( samples.size() );
    std::array<int, 2> count{};
    for ( const auto &sample : samples )
    {
      const double distance = cross( a, b, QgsPointXY( sample.point ) ) / length;
      const int side = distance > 0.0;
      profile.append( { 1.0 - std::abs( distance ) / widths[side], sample.point.z(), side } );
      ++count[side];
    }
    return fitRoofProfile( profile, count, eave, rise, score );
  }

  double ridgeDisplacement( const QgsPolylineXY &first, const QgsPolylineXY &second )
  {
    double distance = 0.0;
    for ( int i = 0; i < first.size(); ++i )
      distance = std::max( distance, first[i].distance( second[i] ) );
    return distance;
  }

  bool refineGable( const QgsGeometry &component, const QVector<BuildingRoof::RoofSample> &samples,
                    QgsPolylineXY &ridge, double &eave, double &rise, double movementLimit )
  {
    const QgsPolylineXY aligned = alignRidgeToEaves( component, ridge );
    const auto eaves = gableEaves( component, ridge );
    const bool fixedDirection = parallelEaveDirection( eaves ).has_value() && ridgeDisplacement( aligned, ridge ) <= movementLimit;
    const QgsPolylineXY &seed = fixedDirection ? aligned : ridge;
    const double offsetLimit = std::min( movementLimit, 0.35 * std::min( eaves[0].width, eaves[1].width ) );
    constexpr double angleLimit = 0.14;
    const double angle = std::atan2( seed.last().y() - seed.first().y(), seed.last().x() - seed.first().x() );
    const QgsPointXY center = interpolate( seed.first(), seed.last(), 0.5 );
    const double halfLength = 0.5 * seed.first().distance( seed.last() );

    // Score all candidates on the same sample subset, then fit the winning position on all samples.
    QVector<BuildingRoof::RoofSample> searchSamples;
    constexpr int sampleBudget = 8000;
    const int stride = std::max( 1, ( static_cast<int>( samples.size() ) + sampleBudget - 1 ) / sampleBudget );
    searchSamples.reserve( std::min( sampleBudget, static_cast<int>( samples.size() ) ) );
    for ( int i = 0; i < samples.size(); i += stride )
      searchSamples.append( samples[i] );

    double bestScore = std::numeric_limits<double>::max();
    double bestOffset = 0.0, bestAngle = 0.0;
    QgsPolylineXY bestRidge;
    const auto evaluate = [&]( double offset, double turn ) {
      if ( std::abs( offset ) > offsetLimit || std::abs( turn ) > angleLimit )
        return;
      const QgsPointXY midpoint( center.x() - offset * std::sin( angle ), center.y() + offset * std::cos( angle ) );
      const double dx = halfLength * std::cos( angle + turn ), dy = halfLength * std::sin( angle + turn );
      QgsPolylineXY candidate{ QgsPointXY( midpoint.x() - dx, midpoint.y() - dy ), QgsPointXY( midpoint.x() + dx, midpoint.y() + dy ) };
      double candidateEave = eave, candidateRise = rise, score = 0.0;
      if ( !fitGableHeights( component, candidate, searchSamples, candidateEave, candidateRise, &score ) || score >= bestScore )
        return;
      candidate = clipRidgeAxis( component, candidate );
      if ( candidate.isEmpty() || ridgeDisplacement( candidate, ridge ) > movementLimit )
        return;
      bestScore = score;
      bestOffset = offset;
      bestAngle = turn;
      bestRidge = std::move( candidate );
    };
    evaluate( 0.0, 0.0 );
    const int turns = fixedDirection ? 0 : 3;
    for ( int i = -3; i <= 3; ++i )
    {
      for ( int j = -turns; j <= turns; ++j )
        evaluate( offsetLimit * i / 3, angleLimit * j / 3 );
    }
    for ( double scale : { 1.0 / 6, 1.0 / 12, 1.0 / 24, 1.0 / 48 } )
    {
      const double offset = bestOffset, turn = bestAngle;
      for ( int i : { -1, 0, 1 } )
      {
        for ( int j = fixedDirection ? 0 : -1; j <= ( fixedDirection ? 0 : 1 ); ++j )
          evaluate( offset + i * scale * offsetLimit, turn + j * scale * angleLimit );
      }
    }
    double refinedEave = eave, refinedRise = rise, refinedScore = 0.0, startingScore = 0.0;
    const bool fitted = !bestRidge.isEmpty() && fitGableHeights( component, bestRidge, samples, refinedEave, refinedRise, &refinedScore );
    const bool startingFit = fitGableHeights( component, ridge, samples, eave, rise, &startingScore );
    if ( fitted && ( !startingFit || refinedScore < startingScore ) )
    {
      ridge = std::move( bestRidge );
      eave = refinedEave;
      rise = refinedRise;
    }
    return fitted || startingFit;
  }

  bool finishPlaneRoof( RoofPatch &patch, const QgsGeometry &component );

  bool addStraightGable( RoofPatch &patch, const QgsGeometry &component, const QgsPolylineXY &vertices, double lift,
                         const GableSideWidths &fitted )
  {
    const QgsPointXY &a = vertices.first();
    const QgsPointXY &b = vertices.last();
    const double length = a.distance( b );
    const double dx = ( b.x() - a.x() ) / length;
    const double dy = ( b.y() - a.y() ) / length;
    const QgsRectangle bounds = component.boundingBox();
    const double reach = 2.0 * std::hypot( bounds.width(), bounds.height() );
    const QgsPointXY start( a.x() - reach * dx, a.y() - reach * dy );
    const QgsPointXY end( a.x() + reach * dx, a.y() + reach * dy );
    const double ridgeHeight = patch.height + lift;
    const auto widths = gableWidths( component, vertices, fitted );

    for ( int side : { -1, 1 } )
    {
      const double width = widths[side > 0];
      if ( width <= geometryTolerance( component ) )
        return false;
      const double nx = -side * dy;
      const double ny = side * dx;
      // The eave width sets the slope, while the template extends beyond the footprint.
      const QgsGeometry halfPlane = QgsGeometry::fromPolygonXY( { { start, end,
        QgsPointXY( end.x() + reach * nx, end.y() + reach * ny ),
        QgsPointXY( start.x() + reach * nx, start.y() + reach * ny ), start } } );
      const QgsGeometry clipped = polygonalPart( component.intersection( halfPlane ) );
      if ( clipped.isEmpty() )
        return false;
      patch.facets.append( { clipped, a, ridgeHeight, -lift * nx / width, -lift * ny / width } );
    }
    if ( !finishPlaneRoof( patch, component ) )
      return false;

    const QgsGeometry roofAxis = QgsGeometry::fromPolylineXY( { start, end } ).intersection( component );
    if ( roofAxis.isNull() )
      return false;
    for ( const QgsGeometry &axisPart : roofAxis.asGeometryCollection() )
    {
      const QgsGeometry visible = axisPart.intersection( patch.geometry );
      for ( const QgsGeometry &part : visible.asGeometryCollection() )
      {
        const QgsPolylineXY line = part.asPolyline();
        for ( int index = 1; index < line.size(); ++index )
          patch.slopeLines.append( qMakePair( QgsPoint( line[index - 1].x(), line[index - 1].y(), ridgeHeight ),
                                             QgsPoint( line[index].x(), line[index].y(), ridgeHeight ) ) );
      }
    }
    return true;
  }

  QgsGeometry clipAtPlane( const QgsGeometry &geometry, const QgsRectangle &bounds, const QgsPointXY &origin,
                           double offset, double dx, double dy )
  {
    if ( geometry.isEmpty() )
      return {};
    const QgsPolylineXY rectangle{ { bounds.xMinimum(), bounds.yMinimum() }, { bounds.xMaximum(), bounds.yMinimum() },
                                   { bounds.xMaximum(), bounds.yMaximum() }, { bounds.xMinimum(), bounds.yMaximum() } };
    const auto valueAt = [&]( const QgsPointXY &point ) {
      return offset + dx * ( point.x() - origin.x() ) + dy * ( point.y() - origin.y() );
    };
    QgsPolylineXY ring;
    QgsPointXY previous = rectangle.last();
    double previousValue = valueAt( previous );
    int inside = 0;
    for ( const QgsPointXY &point : rectangle )
    {
      const double value = valueAt( point );
      inside += value >= 0.0;
      if ( ( previousValue < 0.0 && value > 0.0 ) || ( previousValue > 0.0 && value < 0.0 ) )
        ring.append( interpolate( previous, point, previousValue / ( previousValue - value ) ) );
      if ( value >= 0.0 )
        ring.append( point );
      previous = point;
      previousValue = value;
    }
    if ( inside == rectangle.size() )
      return geometry;
    if ( ring.size() < 3 )
      return {};
    ring.append( ring.first() );
    return polygonalPart( geometry.intersection( QgsGeometry::fromPolygonXY( { ring } ) ) );
  }

  bool finishPlaneRoof( RoofPatch &patch, const QgsGeometry &component )
  {
    const double minimumArea = areaTolerance( component );
    QVector<QgsGeometry> faces;
    double area = 0.0;
    for ( const RoofFacet &facet : std::as_const( patch.facets ) )
    {
      faces.append( facet.geometry );
      area += facet.geometry.area();
    }
    const QgsGeometry covered = QgsGeometry::unaryUnion( faces );
    if ( covered.isEmpty() || area - covered.area() > minimumArea )
      return false;
    const QgsGeometry missing = component.difference( covered );
    if ( missing.isNull() || missing.area() > minimumArea )
      return false;
    patch.slopedArea = component;
    return true;
  }

  bool addTriangulatedFrustum( RoofPatch &patch, const QgsGeometry &outline, const QgsGeometry &top, double lift )
  {
    const QgsGeometry skirt = polygonalPart( outline.difference( top ) );
    if ( skirt.isEmpty() )
      return false;
    QgsGeometry triangles;
    try
    {
      triangles = skirt.constrainedDelaunayTriangulation();
    }
    catch ( const QgsNotSupportedException & )
    {
      return false;
    }
    if ( triangles.isEmpty() )
      return false;

    const QgsGeometry eave = boundaryOf( outline ), plateau = boundaryOf( top );
    const double tolerance = geometryTolerance( outline );
    const auto heightAt = [&]( const QgsPointXY &point ) {
      const QgsGeometry query = QgsGeometry::fromPointXY( point );
      const double toTop = plateau.distance( query );
      const double toEave = eave.distance( query );
      return patch.height + lift * ( toTop <= tolerance ? 1.0 : toEave / ( toEave + toTop ) );
    };
    patch.facets.append( { top, QgsPointXY(), patch.height + lift, 0.0, 0.0 } );
    for ( const QgsGeometry &triangle : triangles.asGeometryCollection() )
    {
      const QgsPolygonXY polygon = triangle.asPolygon();
      if ( polygon.size() != 1 || polygon.first().size() != 4 )
        continue;
      const QgsPolylineXY &ring = polygon.first();
      const QgsPointXY &a = ring[0], &b = ring[1], &c = ring[2];
      const double determinant = cross( a, b, c );
      if ( std::abs( determinant ) <= tolerance * std::max( a.distance( b ), a.distance( c ) ) )
        continue;
      const double z = heightAt( a );
      const double bz = heightAt( b ) - z, cz = heightAt( c ) - z;
      patch.facets.append( { triangle, a, z,
                            ( bz * ( c.y() - a.y() ) - cz * ( b.y() - a.y() ) ) / determinant,
                            ( ( b.x() - a.x() ) * cz - ( c.x() - a.x() ) * bz ) / determinant } );
    }
    return finishPlaneRoof( patch, outline );
  }

  bool addFrustumFacets( RoofPatch &patch, const QgsGeometry &outline, const QgsGeometry &top, double lift )
  {
    if ( outline.isEmpty() || top.isEmpty() || !std::isfinite( lift ) || lift <= 0.0
         || !outline.isGeosValid() || !top.isGeosValid() )
      return false;
    const double tolerance = geometryTolerance( outline );
    const double minimumArea = areaTolerance( outline );
    const QgsGeometry outerHull = outline.convexHull().forcePolygonCounterClockwise();
    const QgsGeometry innerHull = top.convexHull().forcePolygonCounterClockwise();
    if ( top.area() <= minimumArea || outline.area() - top.area() <= minimumArea || !outline.contains( top ) )
      return false;
    if ( outerHull.area() - outline.area() > minimumArea || innerHull.area() - top.area() > areaTolerance( top )
         || !outline.contains( innerHull ) )
      return addTriangulatedFrustum( patch, outline, top, lift );
    const QgsPolygonXY outer = outerHull.asPolygon(), inner = innerHull.asPolygon();
    if ( outer.size() != 1 || inner.size() != 1 || outer.first().size() < 4 || inner.first().size() < 4 )
      return false;

    patch.facets.append( { innerHull, inner.first().first(), patch.height + lift, 0.0, 0.0 } );
    const QgsPointXY origin = outer.first().first();
    QVector<QgsPointXY> normals;
    // Each support direction gives a planar side. Parallel edges give a trapezoid;
    // an edge facing a corner on the other ring gives a triangle.
    for ( const QgsPolylineXY &ring : { outer.first(), inner.first() } )
    {
      for ( int i = 1; i < ring.size(); ++i )
      {
        const QgsPointXY &a = ring[i - 1], &b = ring[i];
        const double length = a.distance( b );
        if ( length <= tolerance )
          continue;
        const QgsPointXY normal( ( b.y() - a.y() ) / length, ( a.x() - b.x() ) / length );
        if ( std::any_of( normals.cbegin(), normals.cend(), [&]( const QgsPointXY &other ) { return normal.distance( other ) <= 1e-10; } ) )
          continue;
        normals.append( normal );
        const auto project = [&]( const QgsPointXY &point ) {
          return normal.x() * ( point.x() - origin.x() ) + normal.y() * ( point.y() - origin.y() );
        };
        QgsMultiPointXY contacts;
        const auto addContacts = [&]( const QgsPolylineXY &points ) {
          double support = -std::numeric_limits<double>::infinity();
          for ( const QgsPointXY &point : points )
            support = std::max( support, project( point ) );
          for ( int j = 0; j + 1 < points.size(); ++j )
          {
            if ( support - project( points[j] ) <= tolerance )
              contacts.append( points[j] );
          }
          return support;
        };
        const double outerSupport = addContacts( outer.first() );
        const double innerSupport = addContacts( inner.first() );
        const double run = outerSupport - innerSupport;
        // A shared eave has no sloping face in plan. The wall builder closes it.
        if ( run <= tolerance )
          continue;
        const QgsGeometry face = QgsGeometry::fromMultiPointXY( contacts ).convexHull();
        if ( face.area() > minimumArea )
          patch.facets.append( { face, origin, patch.height + lift * outerSupport / run,
                                 -lift * normal.x() / run, -lift * normal.y() / run } );
      }
    }
    if ( finishPlaneRoof( patch, outerHull ) )
      return true;
    patch.facets.clear();
    return addTriangulatedFrustum( patch, outline, top, lift );
  }

  struct FrustumRegions
  {
    int upper = -1;
    int lower = -1;
    QgsGeometry outline;
    QgsGeometry top;
  };

  bool isFrustumPlane( const QVariantMap &region )
  {
    return !isRemainder( region ) && !isRoofOpening( region ) && !region.contains( QStringLiteral( "ridge" ) )
           && !region.contains( QStringLiteral( "frustum_top" ) );
  }

  bool isAutomaticRegion( const QVariantMap &region )
  {
    return region.value( QStringLiteral( "automatic_preview" ) ).toBool();
  }

  QgsGeometry frustumSurface( const QgsGeometry &footprint, const QVariantMap &region )
  {
    if ( !isFrustumPlane( region ) )
      return {};
    const auto drawn = regionGeometry( region );
    if ( drawn.isEmpty() || !drawn.isGeosValid() )
      return {};
    return footprint.contains( drawn ) ? drawn : polygonalPart( footprint.intersection( drawn ) );
  }

  FrustumRegions wholeFootprintFrustum( const QgsGeometry &footprint, const QVariantList &regions, int upper )
  {
    const auto top = frustumSurface( footprint, regions[upper].toMap() );
    if ( top.isEmpty() )
      return {};
    const double tolerance = areaTolerance( footprint );
    if ( top.area() <= tolerance || footprint.area() - top.area() <= tolerance )
      return {};

    for ( int lower = 0; lower < regions.size(); ++lower )
    {
      const auto region = regions[lower].toMap();
      if ( isFrustumPlane( region ) && !isAutomaticRegion( region )
           && ( isWholeRegion( footprint, region ) || region.value( QStringLiteral( "whole_support" ) ).toBool() ) )
        return { upper, lower, footprint, top };
    }
    return { upper, -1, footprint, top };
  }

  FrustumRegions drawnFrustum( const QgsGeometry &footprint, const QVariantList &regions, int upper,
                               bool allowTouching )
  {
    const auto clipRegion = [&]( const QVariantMap &entry ) {
      if ( !allowTouching && isAutomaticRegion( entry ) )
        return QgsGeometry();
      return frustumSurface( footprint, entry );
    };
    const auto top = clipRegion( regions[upper].toMap() );
    if ( top.isEmpty() || ( !allowTouching && top.convexHull().area() - top.area() > areaTolerance( top ) ) )
      return {};

    FrustumRegions pair;
    double smallestArea = std::numeric_limits<double>::infinity();
    for ( int lower = 0; lower < regions.size(); ++lower )
    {
      if ( lower == upper )
        continue;
      auto base = clipRegion( regions[lower].toMap() );
      const auto support = storedGeometry( regions[lower].toMap(), QStringLiteral( "slope_support" ) );
      if ( !base.isEmpty() && !support.isEmpty() )
        base = support;
      const double area = base.area();
      if ( base.isEmpty() || area >= smallestArea || area - top.area() <= areaTolerance( base )
           || !base.boundingBox().contains( top.boundingBox() ) || !base.contains( top )
           || ( !allowTouching && ( boundaryOf( base ).distance( top ) <= geometryTolerance( base )
                                    || base.convexHull().area() - area > areaTolerance( base ) ) ) )
        continue;
      pair = { upper, lower, std::move( base ), top };
      smallestArea = area;
    }
    return pair;
  }

  FrustumRegions findFrustumRegions( const QgsGeometry &footprint, const QVariantList &regions, bool automatic, int preferredUpper = -1 )
  {
    if ( preferredUpper >= 0 )
      return drawnFrustum( footprint, regions, preferredUpper, true );

    const QString connectionKey = QStringLiteral( "slope_connection" );
    bool manual = false;
    for ( int upper = regions.size() - 1; upper >= 0; --upper )
    {
      const auto region = regions[upper].toMap();
      if ( !isFrustumPlane( region ) || !region.value( connectionKey ).toBool() )
        continue;
      manual = true;
      const auto pair = wholeFootprintFrustum( footprint, regions, upper );
      if ( pair.upper >= 0 )
        return pair;
    }
    if ( manual || !automatic )
      return {};

    FrustumRegions best;
    for ( int upper = regions.size() - 1; upper >= 0; --upper )
    {
      if ( !regions[upper].toMap().value( connectionKey, automatic ).toBool() )
        continue;
      auto pair = drawnFrustum( footprint, regions, upper, false );
      if ( pair.upper >= 0 && ( best.upper < 0 || pair.outline.area() < best.outline.area() ) )
        best = std::move( pair );
    }
    return best;
  }

  double frustumBaseHeight( const FrustumRegions &pair, const QVariantList &regions, double buildingHeight )
  {
    if ( pair.lower >= 0 )
      return regions[pair.lower].toMap().value( QStringLiteral( "height" ) ).toDouble();
    for ( const QVariant &value : regions )
    {
      const auto region = value.toMap();
      if ( isRemainder( region ) )
        return region.value( QStringLiteral( "height" ), buildingHeight ).toDouble();
    }
    return buildingHeight;
  }

  std::optional<RoofFacet> hipEndFromCorners( const QgsPolylineXY &hull, const QVector<RoofFacet> &sides, const QgsPointXY &tip,
                                             double dx, double dy, double inward, double endWidth, double eave, double top )
  {
    struct Corner
    {
      QgsPointXY point;
      double across;
      double outward;
      double support;
    };
    const auto acrossAt = [&]( const QgsPointXY &point ) {
      return -( point.x() - tip.x() ) * dy + ( point.y() - tip.y() ) * dx;
    };
    const auto outwardAt = [&]( const QgsPointXY &point ) {
      return -inward * ( ( point.x() - tip.x() ) * dx + ( point.y() - tip.y() ) * dy ) / endWidth;
    };
    // Use the local width at this end to find its corners. A projecting bay
    // half way along the building can be wider than either real gable end.
    std::array<double, 2> cornerWidths{};
    for ( const QgsPointXY &point : hull )
    {
      if ( outwardAt( point ) < 0.35 )
        continue;
      const double across = acrossAt( point );
      const int side = across > 0.0;
      cornerWidths[side] = std::max( cornerWidths[side], std::abs( across ) );
    }
    if ( cornerWidths[0] <= 0.0 || cornerWidths[1] <= 0.0 )
      return std::nullopt;

    std::array<QVector<Corner>, 2> corners;
    for ( const QgsPointXY &point : hull )
    {
      const double across = acrossAt( point );
      const double outward = outwardAt( point );
      const int side = across > 0.0;
      const double sideReach = std::abs( across ) / cornerWidths[side];
      if ( sideReach >= 0.6 && outward >= -0.15 )
        corners[side].append( { point, across, outward, std::min( 1.0, sideReach ) + outward } );
    }

    std::optional<RoofFacet> selected;
    double bestSupport = -std::numeric_limits<double>::max();
    const double lift = top - eave;
    for ( const Corner &low : corners[0] )
    {
      for ( const Corner &high : corners[1] )
      {
        const double endAtAxis = ( high.across * low.outward - low.across * high.outward ) / ( high.across - low.across );
        if ( endAtAxis <= 0.15 )
          continue;

        const double lx = low.point.x() - tip.x(), ly = low.point.y() - tip.y();
        const double hx = high.point.x() - tip.x(), hy = high.point.y() - tip.y();
        const double determinant = lx * hy - ly * hx;
        const double lz = sides[0].heightAt( low.point ) - top, hz = sides[1].heightAt( high.point ) - top;
        RoofFacet cap{ {}, tip, top, ( lz * hy - hz * ly ) / determinant, ( lx * hz - hx * lz ) / determinant };
        if ( inward * ( cap.gradientX * dx + cap.gradientY * dy ) <= 0.0 )
          continue;

        // Corner anchors can span several short survey edges. A slightly convex
        // edge can cut the end plane below the reference eave at intermediate points.
        double belowEave = 0.0;
        for ( const QgsPointXY &point : hull )
          belowEave = std::max( belowEave, eave - cap.heightAt( point ) );
        if ( belowEave > lift * 0.12 )
          continue;
        const double support = low.support + high.support - 4.0 * belowEave / lift;
        if ( support > bestSupport )
        {
          bestSupport = support;
          selected = cap;
        }
      }
    }
    return selected;
  }

  bool addHippedRoof( RoofPatch &patch, const QgsGeometry &component, const QgsPolylineXY &ridge, double lift )
  {
    const auto &a = ridge.first(), &b = ridge.last();
    const double length = a.distance( b );
    const double dx = ( b.x() - a.x() ) / length, dy = ( b.y() - a.y() ) / length;
    const double top = patch.height + lift;
    const double tolerance = geometryTolerance( component );
    QgsRectangle bounds = component.boundingBox();
    bounds.grow( 0.02 * std::hypot( bounds.width(), bounds.height() ) );
    const QgsPolylineXY exterior = component.asPolygon().first();
    std::array<double, 2> sideWidths{}, endWidths{};
    // The full hip solid has an envelope in ridge-aligned coordinates. A notch may
    // cross the ridge axis before the outermost corner, so size all faces by projection.
    for ( const QgsPointXY &point : exterior )
    {
      const double x = point.x() - a.x(), y = point.y() - a.y();
      const double along = x * dx + y * dy;
      const double across = -x * dy + y * dx;
      sideWidths[0] = std::max( sideWidths[0], -across );
      sideWidths[1] = std::max( sideWidths[1], across );
      endWidths[0] = std::max( endWidths[0], -along );
      endWidths[1] = std::max( endWidths[1], along - length );
    }
    QVector<RoofFacet> planes;
    for ( int side : { -1, 1 } )
    {
      const double width = sideWidths[side > 0];
      if ( width <= tolerance )
        return false;
      planes.append( { {}, a, top, lift * side * dy / width, -lift * side * dx / width } );
    }
    const QgsPolygonXY hull = component.convexHull().asPolygon();
    for ( int end : { 0, 1 } )
    {
      const auto &tip = ridge[end];
      const double inward = end == 0 ? 1.0 : -1.0;
      const double width = endWidths[end];
      if ( width <= tolerance )
        return false;
      const RoofFacet farthest{ {}, tip, top, lift * inward * dx / width, lift * inward * dy / width };
      const auto cap = hull.isEmpty() ? std::optional<RoofFacet>()
                                     : hipEndFromCorners( hull.first(), planes, tip, dx, dy, inward, width, patch.height, top );
      planes.append( cap.value_or( farthest ) );
    }

    // Intersect the footprint column with the four roof half-spaces. A plane is exposed
    // only where it is lower than the other three.
    for ( int i = 0; i < planes.size(); ++i )
    {
      RoofFacet face = planes[i];
      QgsGeometry area = component;
      for ( int j = 0; j < planes.size() && !area.isEmpty(); ++j )
      {
        if ( i == j )
          continue;
        const RoofFacet &other = planes[j];
        const double offset = other.heightAt( face.origin ) - face.height;
        area = clipAtPlane( area, bounds, face.origin, offset, other.gradientX - face.gradientX, other.gradientY - face.gradientY );
      }
      if ( !area.isEmpty() && area.area() > areaTolerance( component ) )
      {
        face.geometry = std::move( area );
        patch.facets.append( std::move( face ) );
      }
    }
    return finishPlaneRoof( patch, component );
  }

  bool addBentGable( RoofPatch &patch, const QgsGeometry &component, const QgsPolylineXY &ridge, double lift )
  {
    const auto surfaces = BuildingRoof::bentGabledSurface( component, ridge );
    for ( const auto &surface : surfaces )
    {
      const QgsGeometry geometry = polygonalPart( surface.geometry );
      if ( !geometry.isEmpty() )
        patch.facets.append( { geometry, ridge[1], patch.height + lift * surface.fractionAtBend, lift * surface.gradientX, lift * surface.gradientY } );
    }
    return finishPlaneRoof( patch, component );
  }

  bool addRidgeFacets( RoofPatch &patch, const QgsGeometry &outline, const QgsPolylineXY &vertices, double lift,
                       RoofType type = RoofType::None, const GableSideWidths &widths = {} )
  {
    if ( vertices.size() < 2 || vertices.size() > 3 || !std::isfinite( lift ) || lift <= 0.0 )
      return false;

    const double tolerance = geometryTolerance( outline );
    const QgsGeometry ridge = QgsGeometry::fromPolylineXY( vertices );
    if ( !ridge.isSimple() || ridge.length() <= tolerance )
      return false;

    // A straight gable can be clipped along its axis by holes or recesses in a single polygon.
    const bool straightGable = type == RoofType::Gabled;
    if ( ( type == RoofType::Hipped && vertices.size() != 2 ) || ( type == RoofType::BrokenGabled && vertices.size() != 3 ) )
      return false;
    if ( vertices.size() == 2 && type != RoofType::Hipped )
    {
      for ( const QgsGeometry &part : outline.asGeometryCollection() )
      {
        const QgsGeometry boundary = boundaryOf( part );
        if ( straightGable && part.distance( QgsGeometry::fromPointXY( vertices.first() ) ) <= tolerance
             && part.distance( QgsGeometry::fromPointXY( vertices.last() ) ) <= tolerance )
          return addStraightGable( patch, part, vertices, lift, widths );
        if ( boundary.distance( QgsGeometry::fromPointXY( vertices.first() ) ) <= tolerance
             && boundary.distance( QgsGeometry::fromPointXY( vertices.last() ) ) <= tolerance )
          return addStraightGable( patch, part, vertices, lift, widths );
      }
    }
    if ( straightGable )
      return false;

    // Keep all roof parts without a ridge flat, including other parts of a multipart region.
    QgsGeometry component;
    for ( const QgsGeometry &part : outline.asGeometryCollection() )
    {
      const QgsGeometry outside = ridge.difference( part );
      if ( !outside.isNull() && outside.length() <= tolerance )
      {
        component = part;
        break;
      }
    }
    if ( component.isEmpty() )
      return false;

    const QgsGeometry boundary = boundaryOf( component );
    const auto onBoundary = [&boundary, tolerance]( const QgsPointXY &point ) {
      return boundary.distance( QgsGeometry::fromPointXY( point ) ) <= tolerance;
    };
    const bool startsAtEave = onBoundary( vertices.first() );
    const bool endsAtEave = onBoundary( vertices.last() );
    if ( startsAtEave != endsAtEave || ( !startsAtEave && vertices.size() != 2 )
         || ( type == RoofType::Hipped && startsAtEave )
         || ( vertices.size() == 3 && onBoundary( vertices[1] ) ) )
      return false;
    return startsAtEave ? addBentGable( patch, component, vertices, lift ) : addHippedRoof( patch, component, vertices, lift );
  }

  bool makeRidgePreview( RoofPatch &patch, const QgsGeometry &component, const QgsPolylineXY &ridge, RoofType type,
                         const GableSideWidths &widths = {} )
  {
    try
    {
      return addRidgeFacets( patch, component, ridge, 1.0, type, widths );
    }
    catch ( const QgsNotSupportedException & )
    {
      return false;
    }
  }

  bool fitFacetHeights( const RoofPatch &patch, const QVector<BuildingRoof::RoofSample> &samples,
                        double &eave, double &lift, double *score = nullptr )
  {
    if ( samples.isEmpty() )
      return false;
    std::vector<std::unique_ptr<QgsGeometryEngine>> prepared;
    prepared.reserve( patch.facets.size() );
    for ( const RoofFacet &facet : patch.facets )
    {
      auto &engine = prepared.emplace_back( QgsGeometry::createGeometryEngine( facet.geometry.constGet() ) );
      engine->prepareGeometry();
    }
    QVector<ProfileSample> profile;
    profile.reserve( samples.size() );
    std::array<int, 2> counts{};
    for ( const auto &sample : samples )
    {
      const QgsPointXY xy( sample.point );
      const QgsGeometry query = QgsGeometry::fromPointXY( xy );
      for ( int i = 0; i < patch.facets.size(); ++i )
      {
        const RoofFacet &facet = patch.facets[i];
        if ( !facet.geometry.boundingBox().contains( xy ) || !prepared[i]->intersects( query.constGet() ) )
          continue;
        const double fraction = std::min( facet.heightAt( xy ), 1.0 );
        const int side = fraction >= 0.5;
        profile.append( { fraction, sample.point.z(), side } );
        ++counts[side];
        break;
      }
    }
    return fitRoofProfile( profile, counts, eave, lift, score );
  }

  void appendStep( BuildingRoof::Mesh &mesh, const QgsPointXY &a, const QgsPointXY &b,
                   double leftA, double leftB, double rightA, double rightB )
  {
    constexpr double elevationTolerance = 1e-7;
    const double diffA = leftA - rightA;
    const double diffB = leftB - rightB;
    if ( std::abs( diffA ) <= elevationTolerance && std::abs( diffB ) <= elevationTolerance )
      return;
    if ( diffA * diffB < 0 && std::abs( diffA ) > elevationTolerance && std::abs( diffB ) > elevationTolerance )
    {
      const double t = diffA / ( diffA - diffB );
      const QgsPointXY middle = interpolate( a, b, t );
      const double height = leftA + t * ( leftB - leftA );
      appendStep( mesh, a, middle, leftA, height, rightA, height );
      appendStep( mesh, middle, b, height, leftB, height, rightB );
      return;
    }
    if ( diffA + diffB < 0 )
    {
      appendStep( mesh, b, a, rightB, rightA, leftB, leftA );
      return;
    }
    const QgsPoint lowerA( a.x(), a.y(), rightA ), lowerB( b.x(), b.y(), rightB );
    const QgsPoint upperA( a.x(), a.y(), leftA ), upperB( b.x(), b.y(), leftB );
    if ( std::abs( diffA ) > elevationTolerance )
      appendTriangle( mesh, lowerA, lowerB, upperA );
    if ( std::abs( diffB ) > elevationTolerance )
      appendTriangle( mesh, upperA, lowerB, upperB );
    mesh.structureLines.append( qMakePair( upperA, upperB ) );
  }

  struct WallHeights
  {
    double start;
    double end;
  };

  struct RoofOpening
  {
    QgsGeometry geometry;
    double platformHeight;
  };

  std::optional<QVector<RoofFacet>> roofFaces( const QVector<RoofPatch> &patches, const QgsPointXY &center )
  {
    QVector<RoofFacet> faces;
    for ( const auto &patch : patches )
    {
      for ( const auto &facet : patch.facets )
      {
        const QgsGeometry clipped = patch.geometry.intersection( facet.geometry );
        if ( clipped.isNull() )
          return std::nullopt;
        auto area = polygonalPart( clipped );
        if ( !area.isEmpty() )
          faces.append( { std::move( area ), facet.origin, facet.height, facet.gradientX, facet.gradientY } );
      }
      const QgsGeometry difference = patch.slopedArea.isEmpty() ? patch.geometry : patch.geometry.difference( patch.slopedArea );
      if ( difference.isNull() )
        return std::nullopt;
      auto flat = polygonalPart( difference );
      if ( !flat.isEmpty() )
        faces.append( { std::move( flat ), center, patch.height, 0.0, 0.0 } );
    }
    return faces;
  }

  RoofPatch facePatch( const RoofFacet &face )
  {
    RoofPatch patch{ face.geometry, boundaryOf( face.geometry ), face.height, {}, {}, {} };
    if ( face.gradientX != 0.0 || face.gradientY != 0.0 )
    {
      patch.facets.append( face );
      patch.slopedArea = face.geometry;
    }
    return patch;
  }

  QgsGeometry roofHeightIntersection( const RoofFacet &first, const RoofFacet &second, double grid )
  {
    if ( !first.geometry.boundingBox().intersects( second.geometry.boundingBox() ) )
      return {};
    const double dx = second.gradientX - first.gradientX;
    const double dy = second.gradientY - first.gradientY;
    const double gradient = std::hypot( dx, dy );
    if ( gradient <= std::numeric_limits<double>::epsilon() )
      return {};
    const auto overlap = polygonalPart( first.geometry.intersection( second.geometry ) );
    if ( overlap.isEmpty() )
      return {};

    const auto bounds = overlap.boundingBox();
    const auto center = bounds.center();
    const double dz = second.heightAt( center ) - first.heightAt( center );
    double low = std::numeric_limits<double>::infinity(), high = -low;
    auto vertices = overlap.vertices();
    while ( vertices.hasNext() )
    {
      const auto point = vertices.next();
      const double z = dz + dx * ( point.x() - center.x() ) + dy * ( point.y() - center.y() );
      low = std::min( low, z );
      high = std::max( high, z );
    }
    if ( low >= -grid * gradient || high <= grid * gradient )
      return {};

    const double nx = dx / gradient, ny = dy / gradient;
    const QgsPointXY origin( center.x() - nx * dz / gradient, center.y() - ny * dz / gradient );
    const double span = std::hypot( bounds.width(), bounds.height() ) + 4.0 * grid;
    const auto line = QgsGeometry::fromPolylineXY( {
      { origin.x() - ny * span, origin.y() + nx * span },
      { origin.x() + ny * span, origin.y() - nx * span }
    } );
    // Extend the cut just past the overlap boundary so snap-rounding can
    // node it against both roof boundaries, including at shallow angles.
    return line.intersection( overlap.buffer( 4.0 * grid, 1 ) );
  }

  bool buildRoofEnvelope( BuildingRoof::Mesh &mesh, const QVector<RoofFacet> &faces, const QgsGeometry &footprint,
                          double floor, double grid, QVector<RoofPatch> &visiblePatches )
  {
    const auto exterior = boundaryOf( footprint );
    QVector<QgsGeometry> lines{ exterior };
    for ( int i = 0; i < faces.size(); ++i )
    {
      lines.append( boundaryOf( faces[i].geometry ) );
      for ( int j = 0; j < i; ++j )
      {
        auto seam = roofHeightIntersection( faces[i], faces[j], grid );
        if ( !seam.isEmpty() )
          lines.append( std::move( seam ) );
      }
    }

    QgsGeometryParameters precision;
    precision.setGridSize( grid );
    const auto noded = QgsGeometry::unaryUnion( lines, precision );
    if ( noded.isEmpty() )
      return false;
    const auto cells = QgsGeometry::polygonize( { noded } ).asGeometryCollection();

    struct EdgeSides
    {
      const RoofFacet *left = nullptr;
      const RoofFacet *right = nullptr;
    };
    std::map<std::array<double, 4>, EdgeSides> edges;
    const auto nodeKey = [grid]( const QgsPointXY &point ) {
      return std::array<double, 2>{ std::round( point.x() / grid ), std::round( point.y() / grid ) };
    };
    std::map<std::array<double, 2>, QVector<double>> nodeLevels;
    QVector<QPair<QgsGeometry, const RoofFacet *>> panels;
    QVector<QgsGeometry> covered;
    const double seamTolerance = 3.0 * grid;
    for ( const auto &cell : cells )
    {
      const auto sample = cell.pointOnSurface();
      if ( sample.isEmpty() || !footprint.contains( sample ) )
        continue;
      const auto xy = sample.asPoint();
      const RoofFacet *visible = nullptr;
      double highest = -std::numeric_limits<double>::infinity();
      double bestDistance = seamTolerance;
      for ( const auto &face : faces )
      {
        if ( !face.geometry.boundingBox().buffered( bestDistance ).intersects( cell.boundingBox() ) )
          continue;
        const double distance = face.geometry.distance( sample );
        const double height = face.heightAt( xy );
        if ( distance >= 0.0 && ( distance < bestDistance || ( distance == bestDistance && height > highest ) ) )
        {
          visible = &face;
          highest = height;
          bestDistance = distance;
        }
      }
      if ( !visible )
        return false;
      covered.append( cell );
      panels.append( { cell, visible } );
      visiblePatches.append( facePatch( { cell, visible->origin, visible->height, visible->gradientX, visible->gradientY } ) );

      // Both roof cells use precisely the same noded edge. Ring orientation
      // identifies which side owns it, including at the edge of a courtyard.
      const auto rings = cell.forcePolygonCounterClockwise().asPolygon();
      for ( const auto &ring : rings )
        for ( int i = 1; i < ring.size(); ++i )
        {
          const auto &a = ring[i - 1], &b = ring[i];
          if ( a == b )
            continue;
          const bool forward = a.x() < b.x() || ( a.x() == b.x() && a.y() < b.y() );
          const auto &start = forward ? a : b;
          const auto &end = forward ? b : a;
          auto &edge = edges[{ start.x(), start.y(), end.x(), end.y() }];
          auto &side = forward ? edge.left : edge.right;
          if ( side )
            return false;
          side = visible;
          nodeLevels[nodeKey( start )].append( visible->heightAt( start ) );
          nodeLevels[nodeKey( end )].append( visible->heightAt( end ) );
        }
    }

    if ( covered.isEmpty() )
      return false;
    const auto ground = QgsGeometry::unaryUnion( covered, precision );
    const auto unmatched = footprint.symDifference( ground );
    // The snap grid changes coordinates only at numerical precision.
    if ( ground.isEmpty() || unmatched.isNull() || unmatched.area() > std::max( areaTolerance( footprint ), seamTolerance * exterior.length() )
         || !appendSurface( mesh, ground, false, [floor]( const QgsPointXY & ) { return floor; } ) )
      return false;

    double maximumSlope = 1.0;
    for ( const auto &face : faces )
      maximumSlope = std::max( maximumSlope, std::hypot( face.gradientX, face.gradientY ) );
    // The XY snap can shift an equal-height intersection slightly off the
    // mathematical line. Use the same welded Z on both incident faces.
    const double verticalTolerance = std::max( 1e-7, 4.0 * grid * maximumSlope );
    for ( auto &[key, levels] : nodeLevels )
    {
      std::sort( levels.begin(), levels.end() );
      int kept = 1;
      for ( int i = 1; i < levels.size(); ++i )
        if ( levels[i] - levels[kept - 1] > verticalTolerance )
          levels[kept++] = levels[i];
      levels.resize( kept );
    }
    const auto weldedHeight = [&]( const RoofFacet &face, const QgsPointXY &point ) {
      const double height = face.heightAt( point );
      const auto found = nodeLevels.find( nodeKey( point ) );
      if ( found == nodeLevels.end() )
        return height;
      const auto &levels = found->second;
      return *std::min_element( levels.cbegin(), levels.cend(), [height]( double a, double b ) {
        return std::abs( a - height ) < std::abs( b - height );
      } );
    };
    for ( const auto &[cell, face] : std::as_const( panels ) )
      if ( !appendSurface( mesh, cell, true, [&]( const QgsPointXY &point ) { return weldedHeight( *face, point ); } ) )
        return false;

    for ( const auto &[key, sides] : edges )
    {
      const QgsPointXY start( key[0], key[1] ), end( key[2], key[3] );
      if ( !sides.left || !sides.right )
      {
        const auto mid = QgsGeometry::fromPointXY( interpolate( start, end, 0.5 ) );
        const double distance = exterior.distance( mid );
        if ( distance < 0.0 || distance > seamTolerance )
          return false; // A missing interior neighbor cannot become a wall to ground.
      }
      const auto heights = [&]( const RoofFacet *face ) {
        return face ? WallHeights{ weldedHeight( *face, start ), weldedHeight( *face, end ) } : WallHeights{ floor, floor };
      };
      const auto left = heights( sides.left );
      const auto right = heights( sides.right );
      appendStep( mesh, start, end, left.start, left.end, right.start, right.end );
    }
    return true;
  }

  bool cutRoofOpenings( RoofPatch &patch, const QgsGeometry &openingArea )
  {
    if ( openingArea.isEmpty() || !patch.geometry.boundingBox().intersects( openingArea.boundingBox() ) )
      return true;
    const QgsGeometry difference = patch.geometry.difference( openingArea );
    if ( difference.isNull() )
      return false;
    patch.geometry = polygonalPart( difference );
    if ( patch.geometry.isEmpty() )
      return true;

    patch.boundary = boundaryOf( patch.geometry );
    QVector<QPair<QgsPoint, QgsPoint>> visibleLines;
    for ( const auto &axis : std::as_const( patch.slopeLines ) )
    {
      const QgsPointXY a( axis.first ), b( axis.second );
      if ( a == b )
        continue;
      const QgsGeometry visible = QgsGeometry::fromPolylineXY( { a, b } ).intersection( patch.geometry );
      if ( visible.isNull() )
        return false;
      const auto lift = [&]( const QgsPointXY &point ) {
        return QgsPoint( point.x(), point.y(), axis.first.z() + segmentParameter( a, b, point ) * ( axis.second.z() - axis.first.z() ) );
      };
      for ( const QgsGeometry &part : visible.asGeometryCollection() )
      {
        const QgsPolylineXY line = part.asPolyline();
        for ( int i = 1; i < line.size(); ++i )
          visibleLines.append( qMakePair( lift( line[i - 1] ), lift( line[i] ) ) );
      }
    }
    patch.slopeLines = std::move( visibleLines );
    return true;
  }

  void appendPlaneCreases( BuildingRoof::Mesh &mesh, const RoofPatch &patch )
  {
    const double tolerance = geometryTolerance( patch.geometry );
    QVector<QgsGeometry> edges;
    for ( const RoofFacet &facet : patch.facets )
    {
      const QgsGeometry face = polygonalPart( patch.geometry.intersection( facet.geometry ) );
      edges.append( face.isEmpty() ? QgsGeometry() : boundaryOf( face ) );
    }
    for ( int i = 0; i < edges.size(); ++i )
    {
      if ( edges[i].isEmpty() )
        continue;
      const RoofFacet &first = patch.facets[i];
      for ( int j = 0; j < i; ++j )
      {
        const RoofFacet &second = patch.facets[j];
        if ( edges[j].isEmpty()
             || std::hypot( first.gradientX - second.gradientX, first.gradientY - second.gradientY ) <= 1e-10 )
          continue;
        QgsRectangle bounds = edges[i].boundingBox();
        bounds.grow( tolerance );
        if ( !bounds.intersects( edges[j].boundingBox() ) )
          continue;
        QgsGeometry seam = edges[i].intersection( edges[j] );
        if ( seam.length() <= tolerance )
        {
          // Independently clipped faces can have round-off on the same cut line.
          seam = edges[i].intersection( edges[j].buffer( tolerance, 1 ) );
        }
        for ( const QgsGeometry &part : seam.asGeometryCollection() )
        {
          const QgsPolylineXY line = part.asPolyline();
          for ( int k = 1; k < line.size(); ++k )
          {
            const auto &a = line[k - 1], &b = line[k];
            const double za = first.heightAt( a ), zb = first.heightAt( b );
            if ( a.distance( b ) <= 4.0 * tolerance || std::abs( za - second.heightAt( a ) ) > 1e-6
                 || std::abs( zb - second.heightAt( b ) ) > 1e-6 )
              continue;
            mesh.structureLines.append( { QgsPoint( a.x(), a.y(), za ), QgsPoint( b.x(), b.y(), zb ) } );
          }
        }
      }
    }
  }

  void appendFootprintLines( BuildingRoof::Mesh &mesh, const QgsGeometry &footprint, const QVector<RoofPatch> &patches, double floor )
  {
    const double tolerance = geometryTolerance( footprint );
    const auto polygons = footprint.asMultiPolygon();
    for ( const QgsPolygonXY &polygon : polygons )
    {
      for ( const QgsPolylineXY &ring : polygon )
      {
        const int count = ring.size() - 1;
        for ( int i = 0; i < count; ++i )
        {
          const auto &point = ring[i], &next = ring[i + 1], &previous = ring[( i + count - 1 ) % count];
          const QgsPoint foot( point.x(), point.y(), floor );
          mesh.structureLines.append( { foot, QgsPoint( next.x(), next.y(), floor ) } );
          if ( std::abs( cross( previous, point, next ) ) <= tolerance * std::max( point.distance( previous ), point.distance( next ) ) )
            continue;
          const QgsGeometry query = QgsGeometry::fromPointXY( point );
          double height = floor;
          for ( const RoofPatch &patch : patches )
          {
            if ( patch.geometry.distance( query ) > tolerance )
              continue;
            bool onSlope = false;
            for ( const RoofFacet &facet : patch.facets )
            {
              if ( facet.geometry.distance( query ) <= tolerance )
              {
                height = std::max( height, facet.heightAt( point ) );
                onSlope = true;
              }
            }
            if ( !onSlope )
              height = std::max( height, patch.height );
          }
          if ( height > floor + 1e-7 )
            mesh.structureLines.append( { foot, QgsPoint( point.x(), point.y(), height ) } );
        }
      }
    }
  }

  double estimateElevation( const QgsGeometry &region, QgsVectorLayer *layer, const QString &cloudId, double fallback )
  {
    auto *cloud = qobject_cast<QgsPointCloudLayer *>( QgsProject::instance()->mapLayer( cloudId ) );
    if ( !cloud )
      return fallback;
    QgsGeometry cloudRegion = region;
    try
    {
      const QgsCoordinateTransform transform( layer->crs(), cloud->crs(), QgsProject::instance() );
      if ( transform.isValid() && cloudRegion.transform( transform ) != Qgis::GeometryOperationResult::Success )
        return fallback;
    }
    catch ( const QgsCsException & )
    {
      return fallback;
    }

    bool complete = false;
    const auto samples = RoofModelPipeline::collectSamples( cloudRegion, cloudId, &complete );
    if ( !complete || samples.isEmpty() )
      return fallback;
    const QgsGeometry boundary = boundaryOf( cloudRegion );
    auto engine = QgsGeometry::createGeometryEngine( boundary.constGet() );
    QVector<QPair<double, double>> ranked;
    ranked.reserve( samples.size() );
    for ( const BuildingRoof::RoofSample &sample : samples )
    {
      const double distance = engine->distance( &sample.point );
      if ( distance >= 0 && std::isfinite( sample.point.z() ) )
        ranked.append( qMakePair( distance, sample.point.z() ) );
    }
    if ( ranked.isEmpty() )
      return fallback;
    // Use the median of samples closest to the perimeter to reduce the effect of isolated points.
    const int count = std::min( ranked.size(), std::max( 12, ranked.size() / 10 ) );
    std::partial_sort( ranked.begin(), ranked.begin() + count, ranked.end() );
    QVector<double> heights;
    heights.reserve( count );
    for ( int i = 0; i < count; ++i )
      heights.append( ranked[i].second );
    auto median = heights.begin() + count / 2;
    std::nth_element( heights.begin(), median, heights.end() );
    return *median;
  }
}

RoofInteraction::RoofInteraction( QgsMapCanvas *canvas, QgisInterface *iface, Ui::roofedit &ui,
                                  QObject *context, std::function<void()> changed, std::function<void()> previewChanged )
  : mCanvas( canvas )
  , mIface( iface )
  , mUi( ui )
  , mChanged( std::move( changed ) )
  , mPreviewChanged( std::move( previewChanged ) )
{
  QObject::connect( mUi.drawRegionCheckBox, &QCheckBox::toggled, context, [this]( bool enabled ) { setDrawing( enabled ); } );
  QObject::connect( mUi.eavesElevationSpinBox, qOverload<double>( &QDoubleSpinBox::valueChanged ), context, [this]( double height ) {
    const int index = selectedRegion();
    if ( index < 0 || index >= mRegions.size() )
      return;
    if ( !mAdjustingRidge && !isRoofOpening( mRegions[index].toMap() ) )
    {
      const FrustumRegions pair = findFrustumRegions( mFootprint, mRegions, frustumMode() );
      if ( index == pair.upper )
      {
        const double eave = frustumBaseHeight( pair, mRegions, mBaseHeight );
        height = std::max( height, eave + 0.01 );
      }
      else if ( index == pair.lower && pair.upper >= 0 )
      {
        const double peak = mRegions[pair.upper].toMap().value( QStringLiteral( "height" ) ).toDouble();
        height = std::min( height, peak - 0.01 );
      }
      const QSignalBlocker blocker( mUi.eavesElevationSpinBox );
      mUi.eavesElevationSpinBox->setValue( height );
      height = mUi.eavesElevationSpinBox->value();
    }
    QVariantMap region = mRegions[index].toMap();
    if ( region.value( QStringLiteral( "height" ) ).toDouble() == height )
      return;
    region.insert( QStringLiteral( "height" ), height );
    if ( region.contains( QStringLiteral( "detected_source" ) ) )
      region.insert( QStringLiteral( "height_edited" ), true );
    if ( setRegion( index, std::move( region ) ) )
      mChanged();
  } );
  QObject::connect( mUi.drawRidgeCheckBox, &QCheckBox::toggled, context, [this]( bool enabled ) { setRidgeDrawing( enabled ); } );
  QObject::connect( mUi.slopeConnectionCheckBox, &QCheckBox::toggled, context, [this]( bool enabled ) { setSlopeConnection( enabled ); } );
  QObject::connect( mUi.roofOpeningCheckBox, &QCheckBox::toggled, context, [this]( bool enabled ) { setRoofOpening( enabled ); } );
  QObject::connect( mUi.roofTypeComboBox, qOverload<int>( &QComboBox::currentIndexChanged ), context, [this] {
    updateOutline();
    if ( frustumMode() )
      message( QObject::tr( "用区域绘制画棱台的上表面。选中上表面或下表面后，分别调整其高程。" ) );
  } );
  QObject::connect( mUi.roofLiftHeightSpinBox, qOverload<double>( &QDoubleSpinBox::valueChanged ), context, [this]( double lift ) {
    const int index = selectedRegion();
    if ( index < 0 )
      return;
    QVariantMap region = mRegions[index].toMap();
    const bool frustum = region.contains( QStringLiteral( "frustum_top" ) );
    if ( !mAdjustingRidge && !frustum )
      return;
    if ( lift <= 0.0 )
    {
      const QSignalBlocker blocker( mUi.roofLiftHeightSpinBox );
      mUi.roofLiftHeightSpinBox->setValue( 0.01 );
    }
    region.insert( frustum ? QStringLiteral( "frustum_lift" ) : QStringLiteral( "ridge_lift" ), mUi.roofLiftHeightSpinBox->value() );
    if ( setRegion( index, std::move( region ) ) )
      mChanged();
  } );
  mUi.eavesElevationSpinBox->setKeyboardTracking( false );
  mUi.roofLiftHeightSpinBox->setKeyboardTracking( false );
  QObject::connect( mUi.deleteRidgeButton, &QPushButton::clicked, context, [this] { deleteSelectedRoofShape(); } );
  mUi.drawRidgeCheckBox->setToolTip( QObject::tr( "勾选后显示绘制区域的边界。左键在区域内画屋脊，右键或 Enter 完成并用点云拟合。双坡的两端贴边，可加一个内部折点。四面坡画两个内部端点。Ctrl＋左键关闭吸附，Alt＋左键重画。" ) );
  mUi.drawRegionCheckBox->setToolTip( QObject::tr( "右键选择点击的区域，交叠处重复右键切区，Shift＋右键选择整个轮廓。左键落点，Shift＋左键沿用整段边界，Alt＋左键沿边追踪到点击位置。Enter 完成区域或分割线。" ) );
}

RoofInteraction::~RoofInteraction() = default;

void RoofInteraction::load( QgsVectorLayer *layer, const QgsFeature &building, const RoofModelSettings::Selection &saved )
{
  reset();
  mLayer = layer;
  mFootprint = polygonalPart( building.geometry() );
  mRegions = saved.regions;
  mDismissedDetectedRegions = QSet<QString>( saved.dismissedDetectedRegions.cbegin(), saved.dismissedDetectedRegions.cend() );
  QVariantList upperRegions;
  for ( QVariant &value : mRegions )
  {
    QVariantMap region = value.toMap();
    if ( isRoofOpening( region ) || !region.contains( QStringLiteral( "frustum_top" ) )
         || region.contains( QStringLiteral( "frustum_support" ) ) )
      continue;
    const QgsGeometry top = storedGeometry( region, QStringLiteral( "frustum_top" ) );
    if ( top.isEmpty() )
      continue;
    upperRegions.append( regionValue( top, region.value( QStringLiteral( "height" ) ).toDouble()
                                           + region.value( QStringLiteral( "frustum_lift" ) ).toDouble() ) );
    clearRoofShape( region );
    value = std::move( region );
  }
  if ( !upperRegions.isEmpty() )
  {
    mRegions += upperRegions;
    const QSignalBlocker blocker( mUi.roofTypeComboBox );
    mUi.roofTypeComboBox->setCurrentIndex( mUi.roofTypeComboBox->findData( RoofModelSettings::typeId( RoofType::Frustum ) ) );
  }
  updateRemainder( mFootprint, mRegions );
  mHadSavedRegions = !mRegions.isEmpty();
  updateStoredRidges();
  const QString heightField = layer->property( RoofModelSettings::BuildingHeightFieldProperty ).toString();
  mBaseHeight = !heightField.isEmpty() ? RoofModelSettings::sourceBuildingHeight( building, heightField, 10.0 )
                : mRegions.isEmpty() ? RoofModelSettings::sourceBuildingHeight( building, QStringLiteral( "height" ), 3.0 )
                                     : saved.regionBaseHeight;
  mUi.eavesElevationSpinBox->setValue( mRegions.isEmpty() ? mBaseHeight : mRegions.last().toMap().value( QStringLiteral( "height" ) ).toDouble() );
  updateRegionBoundaries();
}

void RoofInteraction::setDetectedRegions( const QVector<RoofRegions::Region> &regions )
{
  mDetectedRegions.clear();
  QHash<QString, int> occurrences;
  for ( const auto &region : regions )
  {
    const QgsGeometry geometry = polygonalPart( region.geometry );
    if ( geometry.isEmpty() || !geometry.isGeosValid() || !std::isfinite( region.height ) )
      continue;
    QVariantMap entry = regionValue( geometry, region.height );
    if ( region.wholeSupport && !region.entireFootprint )
      entry.insert( QStringLiteral( "whole_support" ), true );
    const QString wkb = entry.value( QStringLiteral( "wkb" ) ).toString();
    const QString source = QStringLiteral( "auto:%1:%2" ).arg( wkb ).arg( occurrences[wkb]++ );
    entry.insert( QStringLiteral( "detected_source" ), source );
    mDetectedRegions.append( std::move( entry ) );
  }
  updateRegionBoundaries();
}

void RoofInteraction::setRegionBoundariesVisible( bool visible )
{
  mRegionBoundariesVisible = visible;
  updateRegionBoundaries();
  if ( mOutline ) mOutline->setVisible( visible );
  if ( mVertexHandles ) mVertexHandles->setVisible( visible );
  if ( mRidgeOutline ) mRidgeOutline->setVisible( visible );
  if ( mStoredRidgeOutline ) mStoredRidgeOutline->setVisible( visible );
}

void RoofInteraction::reset()
{
  const QSignalBlocker blocker( mUi.drawRegionCheckBox );
  mUi.drawRegionCheckBox->setChecked( false );
  const QSignalBlocker ridgeBlocker( mUi.drawRidgeCheckBox );
  mUi.drawRidgeCheckBox->setChecked( false );
  cancelRidge();
  mStoredRidgeOutline.reset();
  mOutline.reset();
  mBoundaryOutline.reset();
  mBoundaryHighlight.reset();
  mVertexHandles.reset();
  mRegionBoundary = {};
  mMapRegionBoundary = {};
  mBoundaryPaths.clear();
  mFootprint = {};
  mRegions.clear();
  mDetectedRegions.clear();
  mInteriorRegions.clear();
  mDismissedDetectedRegions.clear();
  mUndoHistory.clear();
  mHadSavedRegions = false;
  cancelDraft();
  mLayer.clear();
}

void RoofInteraction::clearRegions()
{
  const QSignalBlocker blocker( mUi.drawRegionCheckBox );
  mUi.drawRegionCheckBox->setChecked( false );
  mUi.drawRidgeCheckBox->setChecked( false );
  mRegions.clear();
  mDetectedRegions.clear();
  mDismissedDetectedRegions.clear();
  mUndoHistory.clear();
  mHadSavedRegions = false;
  updateRegionBoundaries();
  updateStoredRidges();
  cancelDraft();
}

void RoofInteraction::addToSelection( RoofModelSettings::Selection &selection ) const
{
  selection.regions = mRegions;
  for ( QVariant &value : selection.regions )
  {
    QVariantMap region = value.toMap();
    region.remove( QStringLiteral( "height_edited" ) );
    region.remove( QStringLiteral( "use_detected_shape" ) );
    value = std::move( region );
  }
  selection.regionBaseHeight = mBaseHeight;
  selection.dismissedDetectedRegions = mDismissedDetectedRegions.values();
  selection.dismissedDetectedRegions.sort();
}

void RoofInteraction::addDetectedRegionsToSelection( RoofModelSettings::Selection &selection ) const
{
  const int slopeBase = findFrustumRegions( mFootprint, selection.regions, false ).lower;
  QSet<QString> adoptedSources;
  QVector<QgsGeometry> savedOutlines;
  for ( int i = 0; i < selection.regions.size(); ++i )
  {
    QVariantMap entry = selection.regions[i].toMap();
    if ( isRemainder( entry ) )
      continue;
    const auto edited = mRegions.value( i ).toMap();
    const QString source = edited.value( QStringLiteral( "detected_source" ) ).toString();
    savedOutlines.append( regionGeometry( entry ) );
    if ( !source.isEmpty() )
    {
      adoptedSources.insert( source );
      if ( i != slopeBase && isFrustumPlane( entry ) && !entry.contains( QStringLiteral( "slope_connection" ) )
           && !edited.value( QStringLiteral( "height_edited" ) ).toBool() )
      {
        if ( std::any_of( mDetectedRegions.cbegin(), mDetectedRegions.cend(), [&]( const QVariant &value ) {
          const QVariantMap original = value.toMap();
          return original.value( QStringLiteral( "detected_source" ) ).toString() == source
                 && original.value( QStringLiteral( "wkb" ) ) == entry.value( QStringLiteral( "wkb" ) )
                 && original.value( QStringLiteral( "height" ) ) == entry.value( QStringLiteral( "height" ) );
        } ) )
        {
          entry.insert( QStringLiteral( "automatic_preview" ), true );
          selection.regions[i] = std::move( entry );
        }
      }
    }
  }
  for ( const QVariantList *candidates : { &mDetectedRegions, &mInteriorRegions } )
  {
    for ( const QVariant &value : *candidates )
    {
      QVariantMap entry = value.toMap();
      const QString source = entry.value( QStringLiteral( "detected_source" ) ).toString();
      if ( adoptedSources.contains( source ) || isDismissedDetectedRegion( entry ) )
        continue;
      const QgsGeometry outline = regionGeometry( entry );
      if ( std::any_of( savedOutlines.cbegin(), savedOutlines.cend(), [&]( const QgsGeometry &saved ) { return sameRegionGeometry( outline, saved ); } ) )
        continue;
      entry.insert( QStringLiteral( "automatic_preview" ), true );
      selection.regions.append( std::move( entry ) );
    }
  }
}

bool RoofInteraction::partitionSelection( const QgsGeometry &footprint, RoofModelSettings::Selection &selection )
{
  if ( selection.regions.isEmpty() )
    return true;
  const auto pair = findFrustumRegions( footprint, selection.regions, selection.type == RoofType::Frustum );
  struct Outline
  {
    int index;
    int priority;
    QgsGeometry shape;
  };
  QVector<Outline> ordered;
  for ( int i = 0; i < selection.regions.size(); ++i )
  {
    const auto entry = selection.regions[i].toMap();
    const auto shape = regionGeometry( entry );
    if ( shape.isEmpty() && isRemainder( entry ) )
      continue;
    const bool base = isWholeRegion( footprint, entry ) || entry.value( QStringLiteral( "whole_support" ) ).toBool();
    const int priority = isRoofOpening( entry ) ? 0 : i == pair.upper ? 1 : isRemainder( entry ) ? 5
                         : base ? 4 : isAutomaticRegion( entry ) ? 3 : 2;
    ordered.append( { i, priority, shape } );
  }
  std::stable_sort( ordered.begin(), ordered.end(), []( const Outline &a, const Outline &b ) {
    return a.priority == b.priority ? a.shape.area() < b.shape.area() : a.priority < b.priority;
  } );
  QVector<QgsGeometry> shapes;
  for ( const auto &item : std::as_const( ordered ) )
    shapes.append( item.shape );
  if ( !RoofRegions::partition( footprint, shapes ) )
    return false;

  auto regions = selection.regions;
  for ( int i = 0; i < ordered.size(); ++i )
  {
    const auto &item = ordered[i];
    if ( shapes[i].isEmpty() )
    {
      regions[item.index] = QVariant();
      continue;
    }
    if ( item.shape.isGeosEqual( shapes[i] ) )
      continue;
    auto entry = regions[item.index].toMap();
    preserveRoofSupport( entry );
    if ( isWholeRegion( footprint, entry ) )
      entry.insert( QStringLiteral( "whole_support" ), true );
    if ( item.index == pair.lower && !entry.contains( QStringLiteral( "slope_support" ) ) )
      entry.insert( QStringLiteral( "slope_support" ), geometryValue( pair.outline ) );
    entry.insert( QStringLiteral( "wkb" ), geometryValue( polygonalPart( shapes[i] ) ) );
    regions[item.index] = entry;
  }
  regions.removeAll( QVariant() );
  if ( regions.isEmpty() )
    return false;
  selection.regions = std::move( regions );
  return true;
}

bool RoofInteraction::addDragToSelection( RoofModelSettings::Selection &selection )
{
  if ( mRidgeDragStart && !mRidgeDragPreview.isEmpty() )
  {
    const auto widths = mRidgeType == RoofType::Gabled
                        ? movedGableWidths( mRidgeVertices, mRidgeDragPreview, mGableWidths ) : GableSideWidths{};
    selection.regions[mRidgeRegion] = ridgeRegionValue( mRidgeDragPreview, widths );
    return true;
  }
  return mVertexPress && mMovingVertex && mVertexPreview
         && modifyRegionVertex( VertexEdit::Move, *mMovingVertex, *mVertexPreview, &selection.regions );
}

void RoofInteraction::notifyPreviewChanged()
{
  if ( mPreviewChanged )
    mPreviewChanged();
}

bool RoofInteraction::hasBuilding() const
{
  return mLayer && !mFootprint.isEmpty();
}

bool RoofInteraction::frustumMode() const
{
  return RoofModelSettings::typeFromId( mUi.roofTypeComboBox->currentData().toString() ) == RoofType::Frustum;
}

int RoofInteraction::slopeConnectionUpper( int activeUpper, int activeLower ) const
{
  const int selected = mAdjustingRegionIndex;
  if ( selected < 0 )
    return -1;
  const auto region = mRegions[selected].toMap();
  if ( isRoofOpening( region ) )
    return -1;
  const bool remainder = isRemainder( region );
  if ( activeUpper >= 0 && ( selected == activeUpper || selected == activeLower || ( activeLower < 0 && remainder ) ) )
    return activeUpper;
  if ( wholeFootprintFrustum( mFootprint, mRegions, selected ).upper >= 0 )
    return selected;
  if ( !remainder && !isWholeRegion( mFootprint, region ) )
    return -1;
  int candidate = -1;
  for ( int upper = mRegions.size() - 1; upper >= 0; --upper )
  {
    const auto pair = wholeFootprintFrustum( mFootprint, mRegions, upper );
    if ( pair.upper >= 0 && ( pair.lower == selected || ( pair.lower < 0 && remainder ) ) )
    {
      if ( candidate >= 0 )
        return -1;
      candidate = upper;
    }
  }
  return candidate;
}

void RoofInteraction::setSlopeConnection( bool slope )
{
  const auto active = findFrustumRegions( mFootprint, mRegions, frustumMode() );
  const int index = slopeConnectionUpper( active.upper, active.lower );
  if ( index < 0 )
    return;
  const QString key = QStringLiteral( "slope_connection" );
  QVariantList regions = mRegions;
  QVariantMap region = regions[index].toMap();
  if ( slope )
  {
    const auto pair = wholeFootprintFrustum( mFootprint, regions, index );
    RoofPatch candidate{ pair.outline, {}, 0.0, {}, {}, {} };
    if ( pair.upper < 0 || !addFrustumFacets( candidate, pair.outline, pair.top, 1.0 ) )
    {
      updateOutline();
      message( QObject::tr( "无法将此上表面连接到建筑外轮廓，请检查区域边界。" ), Qgis::MessageLevel::Warning );
      return;
    }
    for ( int other = 0; other < regions.size(); ++other )
    {
      if ( other == index )
        continue;
      QVariantMap previous = regions[other].toMap();
      if ( previous.value( key ).toBool() )
      {
        previous.remove( key );
        regions[other] = std::move( previous );
      }
    }
    const double upper = region.value( QStringLiteral( "height" ) ).toDouble();
    if ( upper <= frustumBaseHeight( pair, regions, mBaseHeight ) )
      message( QObject::tr( "上表面高程需要高于建筑檐口，才能生成坡面。" ), Qgis::MessageLevel::Warning );
  }
  region.insert( key, slope );
  regions[index] = std::move( region );
  if ( setRegions( std::move( regions ) ) )
  {
    updateOutline();
    mChanged();
  }
}

void RoofInteraction::setRoofOpening( bool opening )
{
  const int index = mAdjustingRegionIndex;
  if ( index < 0 )
    return;
  QVariantMap region = mRegions[index].toMap();
  if ( opening && ( isRemainder( region ) || isWholeRegion( mFootprint, region ) ) )
    return;
  if ( opening )
    region.insert( QStringLiteral( "roof_opening" ), true );
  else
    region.remove( QStringLiteral( "roof_opening" ) );
  if ( setRegion( index, std::move( region ) ) )
  {
    updateRegionBoundaries();
    updateOutline();
    updateDeleteRidgeButton();
    updateStoredRidges();
    mChanged();
    if ( opening )
      message( QObject::tr( "已在红色选区生成平台。调整开口平台高程可改变平台高度，周边按高差接竖面。" ) );
  }
}

bool RoofInteraction::initializeFrustum( QVariantList &regions, int index )
{
  const FrustumRegions pair = findFrustumRegions( mFootprint, regions, frustumMode() );
  if ( pair.upper < 0 || pair.lower < 0 || ( index != pair.upper && index != pair.lower ) )
    return false;
  QVariantMap upper = regions[pair.upper].toMap();
  QVariantMap lower = regions[pair.lower].toMap();
  double baseHeight = lower.value( QStringLiteral( "height" ) ).toDouble();
  double topHeight = upper.value( QStringLiteral( "height" ) ).toDouble();
  RoofPatch profile{ pair.outline, {}, 0.0, {}, {}, {} };
  double fittedBase = baseHeight, fittedLift = std::max( 1.0, topHeight - baseHeight );
  const auto observations = BuildingRoof::upperRoofObservations( pair.outline, collectRidgeSamples( pair.outline ) );
  const bool fitted = addFrustumFacets( profile, pair.outline, pair.top, 1.0 )
                      && fitFacetHeights( profile, observations, fittedBase, fittedLift );
  bool usedFit = fitted;
  if ( index == pair.lower )
    baseHeight = fitted ? fittedBase : baseHeight;
  if ( index == pair.upper )
  {
    topHeight = fitted ? fittedBase + fittedLift : topHeight;
    if ( topHeight <= baseHeight )
    {
      topHeight = baseHeight + 1.0;
      usedFit = false;
    }
  }
  else if ( baseHeight >= topHeight )
  {
    baseHeight = topHeight - 1.0;
    usedFit = false;
  }

  upper.insert( QStringLiteral( "height" ), topHeight );
  lower.insert( QStringLiteral( "height" ), baseHeight );
  regions[pair.upper] = upper;
  regions[pair.lower] = lower;
  return usedFit;
}

bool RoofInteraction::setRegions( QVariantList regions )
{
  if ( regions == mRegions )
    return false;
  updateRemainder( mFootprint, regions );
  mUndoHistory.append( UndoState{ mRegions, mDismissedDetectedRegions, selectedRegion(), mAdjustingRidge } );
  mRegions = std::move( regions );
  return true;
}

bool RoofInteraction::setRegion( int index, QVariantMap region )
{
  if ( mRegions[index].toMap() == region )
    return false;
  region.remove( QStringLiteral( "automatic_preview" ) );
  QVariantList regions = mRegions;
  regions[index] = std::move( region );
  return setRegions( std::move( regions ) );
}

int RoofInteraction::selectedRegion() const
{
  return mAdjustingRidge ? mRidgeRegion : mAdjustingRegionIndex;
}

void RoofInteraction::updateDeleteRidgeButton()
{
  const int index = selectedRegion();
  const QVariantMap region = index >= 0 && index < mRegions.size() ? mRegions[index].toMap() : QVariantMap();
  const bool frustum = region.contains( QStringLiteral( "frustum_top" ) );
  mUi.deleteRidgeButton->setText( frustum ? QObject::tr( "删除棱台" ) : QObject::tr( "删除屋脊" ) );
  mUi.deleteRidgeButton->setToolTip( QObject::tr( "删除所选屋顶形状，保留区域和檐口高程。Ctrl+Z 可撤销。" ) );
  mUi.deleteRidgeButton->setEnabled( !isRoofOpening( region ) && ( frustum || region.contains( QStringLiteral( "ridge" ) ) ) );
}

void RoofInteraction::deleteSelectedRoofShape()
{
  const int index = selectedRegion();
  if ( index < 0 || index >= mRegions.size() || mVertexPress || mRidgeDragStart )
    return;
  QVariantMap region = mRegions[index].toMap();
  if ( !region.contains( QStringLiteral( "ridge" ) ) && !region.contains( QStringLiteral( "frustum_top" ) ) )
    return;
  clearRoofShape( region );
  setRegion( index, std::move( region ) );
  // Keep the original region selected so its eaves can still be adjusted.
  mUi.drawRegionCheckBox->setChecked( true );
  selectRegion( index );
  const QSignalBlocker liftBlocker( mUi.roofLiftHeightSpinBox );
  mUi.roofLiftHeightSpinBox->setValue( 0.0 );
  updateDeleteRidgeButton();
  updateStoredRidges();
  updateOutline();
  mChanged();
  message( QObject::tr( "已删除所选区域的屋顶形状。Ctrl+Z 可撤销。" ) );
}

void RoofInteraction::undo()
{
  if ( !hasBuilding() || cancelDrag() )
    return;
  if ( !mVertices.isEmpty() || ( !mAdjustingRidge && !mRidgeVertices.isEmpty() ) )
  {
    removeLastSketchPoint();
    return;
  }
  if ( mUndoHistory.isEmpty() )
    return;

  UndoState state = mUndoHistory.takeLast();
  cancelDraft();
  cancelRidge();
  mRegions = std::move( state.regions );
  mDismissedDetectedRegions = std::move( state.dismissedDetectedRegions );
  if ( mRegions.isEmpty() )
    mUi.drawRidgeCheckBox->setChecked( false );
  if ( state.selectedRegion >= 0 && state.selectedRegion < mRegions.size() )
  {
    if ( state.ridgeSelected && mRegions[state.selectedRegion].toMap().contains( QStringLiteral( "ridge" ) ) )
    {
      mUi.drawRidgeCheckBox->setChecked( true );
      if ( !selectRidgeRegion( state.selectedRegion ) || !restoreRidge() )
      {
        mUi.drawRegionCheckBox->setChecked( true );
        selectRegion( state.selectedRegion );
      }
    }
    else
    {
      mUi.drawRegionCheckBox->setChecked( true );
      selectRegion( state.selectedRegion );
    }
  }
  updateRegionBoundaries();
  updateStoredRidges();
  updateDeleteRidgeButton();
  mChanged();
  message( QObject::tr( "已撤销上一次屋顶编辑。" ) );
}

bool RoofInteraction::hasUnfinishedEdit() const
{
  return !mVertices.isEmpty() || ( !mAdjustingRidge && !mRidgeVertices.isEmpty() ) || mVertexPress || mRidgeDragStart;
}

bool RoofInteraction::hasRemovedSavedRegions() const
{
  return mHadSavedRegions && mRegions.isEmpty();
}

void RoofInteraction::setDrawing( bool enabled )
{
  if ( enabled )
  {
    mUi.drawRidgeCheckBox->setChecked( false );
    if ( mCanvas )
      mCanvas->setFocus();
    message( QObject::tr( "右键选区，左键落点。点回起点闭合，Enter 完成区域或分割线。" ) );
  }
  else
    cancelDraft();
  updateRegionBoundaries();
  updateStoredRidges();
}

void RoofInteraction::cancelDraft()
{
  const bool wasPreviewing = mVertexPreview.has_value();
  mVertices.clear();
  mMiddlePress.reset();
  mAdjustingRegion = {};
  mAdjustingRegionIndex = -1;
  mMovingVertex.reset();
  mVertexPreview.reset();
  mVertexPress.reset();
  highlightBoundary( -1 );
  updateOutline();
  updateDeleteRidgeButton();
  if ( wasPreviewing )
    notifyPreviewChanged();
}

bool RoofInteraction::cancelDrag()
{
  mMiddlePress.reset();
  if ( mVertexPress )
  {
    mMovingVertex.reset();
    mVertexPress.reset();
    mVertexPreview.reset();
    updateOutline();
    notifyPreviewChanged();
    return true;
  }
  if ( mRidgeDragStart )
  {
    mRidgeDragStart.reset();
    mDraggedRidgeVertex = -1;
    mRidgeDragPreview.clear();
    updateRidgeOutline();
    notifyPreviewChanged();
    return true;
  }
  return false;
}

bool RoofInteraction::press( QgsMapMouseEvent *event )
{
  if ( !hasBuilding() || !mCanvas )
    return false;
  const QgsPointXY mapPoint = event->originalMapPoint();
  const bool drawing = mUi.drawRegionCheckBox->isChecked();
  if ( event->button() == Qt::RightButton && event->modifiers().testFlag( Qt::ShiftModifier ) )
  {
    if ( mFootprint.intersects( QgsGeometry::fromPointXY( mCanvas->mapSettings().mapToLayerCoordinates( mLayer, mapPoint ) ) ) )
      selectWholeFootprint();
    return true;
  }
  if ( event->button() == Qt::RightButton && mUi.drawRidgeCheckBox->isChecked()
       && !mAdjustingRidge && !mRidgeVertices.isEmpty() )
  {
    startRidgeAdjustment();
    return true;
  }
  if ( event->button() == Qt::RightButton && !mUi.drawRidgeCheckBox->isChecked() )
  {
    if ( !drawing && mFootprint.intersects( QgsGeometry::fromPointXY( mCanvas->mapSettings().mapToLayerCoordinates( mLayer, mapPoint ) ) ) )
      mUi.drawRegionCheckBox->setChecked( true );
    if ( mUi.drawRegionCheckBox->isChecked() && !switchRegion( mapPoint ) )
      deselectRegion();
    return true;
  }
  if ( event->button() != Qt::LeftButton )
    return false;
  cancelDrag();
  if ( mVertices.isEmpty() && ( mAdjustingRidge || mRidgeVertices.isEmpty() ) )
  {
    const auto &settings = mCanvas->mapSettings();
    const QgsPointXY point = settings.mapToLayerCoordinates( mLayer, mapPoint );
    if ( !mFootprint.intersects( QgsGeometry::fromPointXY( point ) ) )
    {
      QgsPointXY nearest;
      int next = -1;
      if ( boundaryOf( mFootprint ).closestSegmentWithContext( point, nearest, next ) < 0.0
           || settings.layerToMapCoordinates( mLayer, nearest ).distance( mapPoint ) > 8.0 * settings.mapUnitsPerPixel() )
        return false;
    }
  }
  if ( mUi.drawRidgeCheckBox->isChecked() )
    return pressRidge( event );

  if ( mVertices.isEmpty() && event->modifiers() == Qt::NoModifier )
  {
    if ( editRegionVertex( event ) )
      return true;
    if ( drawing )
    {
      // Keep the selection through the first press of an edge double-click.
      if ( canMoveRegionVertices() && regionEdgeAt( activeRegionShape(), mapPoint ) )
        return true;
    }
    else
    {
      const int ridge = ridgeAt( mapPoint );
      if ( ridge >= 0 )
      {
        pickRidge( ridge, event );
        return true;
      }
      int region = regionAt( mapPoint );
      if ( region < 0 )
        region = adoptDetectedRegion( QgsGeometry::fromPointXY( mCanvas->mapSettings().mapToLayerCoordinates( mLayer, mapPoint ) ) );
      if ( region >= 0 )
      {
        mUi.drawRegionCheckBox->setChecked( true );
        selectRegion( region );
        editRegionVertex( event );
        return true;
      }
    }
  }
  if ( !drawing )
    return false;
  const bool reuseSegment = event->modifiers().testFlag( Qt::ShiftModifier );
  if ( mVertices.isEmpty() && !reuseSegment )
    cancelDraft();

  RegionPoint vertex = regionPoint( event );
  if ( reuseSegment )
  {
    const auto trace = traceSelectedSegment( vertex );
    if ( trace.isEmpty() )
    {
      message( QObject::tr( "请点击建筑外轮廓或已绘制区域的边界线段。" ), Qgis::MessageLevel::Warning );
      return true;
    }
    if ( mVertices.isEmpty() )
      cancelDraft();
    mVertices += trace;
    if ( mVertices.size() >= 4 && mVertices.first().point == mVertices.last().point )
      finishRegionSketch( false );
    else
    {
      highlightBoundary( vertex.boundaryVertex );
      updateOutline();
    }
    return true;
  }
  const auto &settings = mCanvas->mapSettings();
  const bool closesRegion = mVertices.size() >= 3
                            && settings.layerToMapCoordinates( mLayer, mVertices.first().point ).distance( mapPoint )
                               <= 8.0 * settings.mapUnitsPerPixel();
  if ( closesRegion )
    vertex = mVertices.first();
  if ( event->modifiers().testFlag( Qt::AltModifier ) && !mVertices.isEmpty() )
  {
    const auto trace = traceBoundary( mVertices.last(), vertex );
    if ( trace.isEmpty() )
    {
      message( QObject::tr( "沿边绘制时，请在同一条边界上落下起点和终点。" ), Qgis::MessageLevel::Warning );
      return true;
    }
    mVertices += trace;
  }
  else if ( mVertices.isEmpty() || mVertices.last().point != vertex.point )
    mVertices.append( vertex );

  if ( closesRegion )
    finishRegionSketch( false );
  else
  {
    highlightBoundary( vertex.boundaryVertex );
    updateOutline();
  }
  return true;
}

void RoofInteraction::finishRegionSketch( bool allowSplit )
{
  QgsPolylineXY vertices;
  vertices.reserve( mVertices.size() );
  for ( const RegionPoint &vertex : std::as_const( mVertices ) )
    vertices.append( vertex.point );

  if ( allowSplit && vertices.size() >= 2 && vertices.first() != vertices.last()
       && mVertices.first().boundaryVertex >= 0 && mVertices.last().boundaryVertex >= 0 )
  {
    if ( splitRegions( vertices ) )
    {
      cancelDraft();
      updateRegionBoundaries();
      updateStoredRidges();
      mChanged();
      message( QObject::tr( "区域已分割。右键选择一块调高程，左键可继续画分割线。" ) );
    }
    else
      message( QObject::tr( "分割线未切出新区域。请让线穿过区域内部，可按退格撤回顶点。" ), Qgis::MessageLevel::Warning );
    return;
  }
  if ( vertices.size() < 3 )
  {
    message( QObject::tr( "分割线的两端需要吸附边界。绘制闭合区域需要至少三个不同的顶点。" ), Qgis::MessageLevel::Warning );
    return;
  }
  if ( vertices.first() != vertices.last() )
    vertices.append( vertices.first() );
  const QgsGeometry region = QgsGeometry::fromPolygonXY( { vertices } );
  if ( region.area() <= 0.0 || !region.isGeosValid() )
  {
    message( QObject::tr( "绘制区域无效。可按退格撤回顶点，再重新闭合。" ), Qgis::MessageLevel::Warning );
    return;
  }
  const QgsGeometry clipped = polygonalPart( region.intersection( mFootprint ) );
  if ( clipped.isEmpty() || clipped.area() <= 0.0 )
  {
    message( QObject::tr( "绘制区域与所选建筑没有重叠。" ), Qgis::MessageLevel::Warning );
    return;
  }
  addRegion( clipped );
}

int RoofInteraction::regionAt( const QgsPointXY &mapPoint, int after, bool includeWhole, bool includeOpenings, bool includeRemainder ) const
{
  const QgsGeometry point = QgsGeometry::fromPointXY( mCanvas->mapSettings().mapToLayerCoordinates( mLayer, mapPoint ) );
  if ( !mFootprint.intersects( point ) )
    return -1;
  int wholeIndex = -1;
  for ( int offset = 1; offset <= mRegions.size(); ++offset )
  {
    const int index = ( after + offset ) % mRegions.size();
    const QVariantMap region = mRegions[index].toMap();
    if ( ( !includeOpenings && isRoofOpening( region ) ) || ( !includeRemainder && isRemainder( region ) )
         || !regionGeometry( region ).intersects( point ) )
      continue;
    if ( !isWholeRegion( mFootprint, region ) )
      return index;
    if ( includeWhole && wholeIndex < 0 )
      wholeIndex = index;
  }
  return wholeIndex;
}

bool RoofInteraction::isDismissedDetectedRegion( const QVariantMap &region ) const
{
  if ( mDismissedDetectedRegions.isEmpty() )
    return false;
  if ( mDismissedDetectedRegions.contains( region.value( QStringLiteral( "detected_source" ) ).toString() )
       || mDismissedDetectedRegions.contains( region.value( QStringLiteral( "wkb" ) ).toString() ) )
    return true;
  const QgsGeometry shape = regionGeometry( region );
  return std::any_of( mDismissedDetectedRegions.cbegin(), mDismissedDetectedRegions.cend(), [&]( const QString &value ) {
    if ( value.startsWith( QStringLiteral( "auto:" ) ) )
      return false;
    return sameRegionGeometry( geometryFromValue( value ), shape );
  } );
}

int RoofInteraction::adoptDetectedRegion( const QgsGeometry &point, DetectedRegionHit hit, double snapPixels )
{
  if ( hit != DetectedRegionHit::WholeFootprint && snapPixels <= 0.0 && !mFootprint.intersects( point ) )
    return -1;
  const auto isAvailable = [&]( const QVariantMap &region ) {
    const QVariant source = region.value( QStringLiteral( "detected_source" ) );
    const QVariant wkb = region.value( QStringLiteral( "wkb" ) );
    return !isDismissedDetectedRegion( region )
           && std::none_of( mRegions.cbegin(), mRegions.cend(), [&]( const QVariant &existing ) {
                const QVariantMap item = existing.toMap();
                const QVariant existingSource = item.value( QStringLiteral( "detected_source" ) );
                return !isRemainder( item ) && ( existingSource.isValid() ? existingSource == source
                                                                         : item.value( QStringLiteral( "wkb" ) ) == wkb );
              } );
  };

  QVariantMap chosen;
  QVariantMap nearestRegion;
  double chosenArea = std::numeric_limits<double>::infinity();
  double nearestDistance = snapPixels > 0.0 ? snapPixels * mCanvas->mapUnitsPerPixel() : 0.0;
  for ( const QVariant &value : std::as_const( mDetectedRegions ) )
  {
    const QVariantMap region = value.toMap();
    if ( hit == DetectedRegionHit::LocalSurface && isWholeRegion( mFootprint, region ) )
      continue;
    const QgsGeometry shape = regionGeometry( region );
    const bool matches = hit == DetectedRegionHit::WholeFootprint ? shape.isGeosEqual( mFootprint ) : shape.intersects( point );
    if ( ( !matches && nearestDistance <= 0.0 ) || !isAvailable( region ) )
      continue;
    if ( matches )
    {
      chosen = region;
      chosenArea = shape.area();
      break;
    }
    if ( nearestDistance > 0.0 )
    {
      QgsPointXY closest;
      int next = -1;
      if ( boundaryOf( shape ).closestSegmentWithContext( point.asPoint(), closest, next ) < 0.0 )
        continue;
      const auto &settings = mCanvas->mapSettings();
      const double distance = settings.layerToMapCoordinates( mLayer, closest ).distance( settings.layerToMapCoordinates( mLayer, point.asPoint() ) );
      if ( distance < nearestDistance )
      {
        nearestRegion = region;
        nearestDistance = distance;
      }
    }
  }

  QgsGeometry interiorShape;
  if ( hit != DetectedRegionHit::WholeFootprint )
  {
    for ( const QVariant &value : std::as_const( mInteriorRegions ) )
    {
      const QVariantMap region = value.toMap();
      const QgsGeometry shape = regionGeometry( region );
      const double area = shape.area();
      if ( area >= chosenArea || !shape.contains( point ) || !isAvailable( region ) )
        continue;
      chosen = region;
      chosenArea = area;
      interiorShape = shape;
    }
  }
  if ( chosen.isEmpty() )
    chosen = nearestRegion;
  if ( chosen.isEmpty() )
    return -1;
  if ( !interiorShape.isEmpty() )
    chosen.insert( QStringLiteral( "height" ), estimateElevation( interiorShape, mLayer, mUi.pointCloudComboBox->currentData().toString(), mBaseHeight ) );
  QVariantList regions = mRegions;
  regions.append( std::move( chosen ) );
  setRegions( std::move( regions ) );
  updateRegionBoundaries();
  if ( !interiorShape.isEmpty() )
    mChanged();
  return mRegions.size() - 1;
}

bool RoofInteraction::switchRegion( const QgsPointXY &mapPoint )
{
  if ( !mVertices.isEmpty() || mVertexPress )
  {
    message( QObject::tr( "请先完成当前草图，或按 Esc 取消。" ) );
    return true;
  }
  const QgsGeometry point = QgsGeometry::fromPointXY( mCanvas->mapSettings().mapToLayerCoordinates( mLayer, mapPoint ) );
  if ( !mFootprint.intersects( point ) )
    return false;
  const int index = regionAt( mapPoint, mAdjustingRegionIndex, false, true, false );
  if ( index >= 0 && std::any_of( mRegions.cbegin(), mRegions.cend(), [&]( const QVariant &value ) {
    const QVariantMap region = value.toMap();
    return isRoofOpening( region ) && regionGeometry( region ).intersects( point );
  } ) )
  {
    selectRegion( index );
    return true;
  }
  FrustumRegions pair = findFrustumRegions( mFootprint, mRegions, frustumMode() );
  if ( pair.upper < 0 || !pair.outline.intersects( point ) )
  {
    for ( int upper = mRegions.size() - 1; upper >= 0; --upper )
    {
      const QVariant choice = mRegions[upper].toMap().value( QStringLiteral( "slope_connection" ) );
      if ( !choice.isValid() || choice.toBool() )
        continue;
      const auto vertical = findFrustumRegions( mFootprint, mRegions, false, upper );
      if ( vertical.lower >= 0 && vertical.outline.intersects( point ) )
      {
        pair = vertical;
        break;
      }
    }
  }
  if ( pair.upper >= 0 && pair.outline.intersects( point ) )
  {
    if ( pair.top.intersects( point ) )
    {
      selectRegion( pair.upper );
      return true;
    }
    if ( pair.lower >= 0 && ( index < 0 || index == pair.lower ) )
    {
      const QVariantMap lower = mRegions[pair.lower].toMap();
      if ( !isRemainder( lower ) && regionGeometry( lower ).intersects( point ) )
      {
        selectRegion( pair.lower );
        return true;
      }
    }
  }
  if ( index >= 0 && index != mAdjustingRegionIndex && !mAdjustingRegion.intersects( point ) )
  {
    selectRegion( index );
    return true;
  }
  const int detected = adoptDetectedRegion( point, DetectedRegionHit::LocalSurface );
  if ( detected >= 0 )
  {
    selectRegion( detected );
    return true;
  }
  if ( index >= 0 )
  {
    selectRegion( index );
    return true;
  }
  const int adoptedWhole = adoptDetectedRegion( {}, DetectedRegionHit::WholeFootprint );
  const int whole = adoptedWhole >= 0 ? adoptedWhole : regionAt( mapPoint, mAdjustingRegionIndex, true, true, false );
  if ( whole >= 0 && mRegions[whole].toMap().contains( QStringLiteral( "detected_source" ) ) )
  {
    selectRegion( whole );
    return true;
  }
  return false;
}

void RoofInteraction::selectRegion( int index )
{
  if ( index == mAdjustingRegionIndex )
    return;
  const QgsGeometry region = polygonalPart( mFootprint.intersection( regionGeometry( mRegions[index].toMap() ) ) );
  if ( region.isEmpty() )
    return;
  cancelDraft();
  mAdjustingRegionIndex = index;
  mAdjustingRegion = region;
  const QVariantMap values = mRegions[index].toMap();
  const QSignalBlocker eaveBlocker( mUi.eavesElevationSpinBox );
  const QSignalBlocker liftBlocker( mUi.roofLiftHeightSpinBox );
  mUi.eavesElevationSpinBox->setValue( values.value( QStringLiteral( "height" ) ).toDouble() );
  mUi.roofLiftHeightSpinBox->setValue( values.value( QStringLiteral( "frustum_lift" ), values.value( QStringLiteral( "ridge_lift" ) ) ).toDouble() );
  updateOutline();
  updateDeleteRidgeButton();
  message( ( isRoofOpening( values )
             ? QObject::tr( "已选屋顶开口 %1/%2。交叠处重复右键可切区。" )
             : QObject::tr( "已选区域 %1/%2。交叠处重复右键可切区，滚轮调檐口。" ) ).arg( index + 1 ).arg( mRegions.size() ) );
}

void RoofInteraction::selectWholeFootprint()
{
  if ( !hasBuilding() )
    return;
  if ( hasUnfinishedEdit() )
  {
    message( QObject::tr( "请先完成当前草图，或按 Esc 取消。" ), Qgis::MessageLevel::Warning );
    return;
  }
  mUi.drawRegionCheckBox->setChecked( true );
  for ( int index = 0; index < mRegions.size(); ++index )
  {
    if ( isWholeRegion( mFootprint, mRegions[index].toMap() ) )
    {
      selectRegion( index );
      return;
    }
  }
  const int detected = adoptDetectedRegion( {}, DetectedRegionHit::WholeFootprint );
  if ( detected >= 0 )
  {
    selectRegion( detected );
    return;
  }
  addRegion( mFootprint, RegionKind::Whole );
}

void RoofInteraction::deselectRegion()
{
  if ( !hasSelectedRegion() )
    return;
  cancelDraft();
  message( QObject::tr( "已退出选区。滚轮缩放视图，可左键绘制新区域或右键重新选区。" ) );
}

void RoofInteraction::addRegion( const QgsGeometry &region, RegionKind kind )
{
  double height = kind != RegionKind::Drawn && !mRegions.isEmpty()
                  ? mBaseHeight : estimateElevation( region, mLayer, mUi.pointCloudComboBox->currentData().toString(), mBaseHeight );
  const QVariantMap entry = regionValue( region, height );
  QVariantList regions = mRegions;
  const int index = regions.size();
  regions.append( entry );
  const bool fitted = kind == RegionKind::Drawn && frustumMode() && initializeFrustum( regions, index );
  setRegions( std::move( regions ) );
  cancelDraft();
  updateRegionBoundaries();
  updateStoredRidges();
  selectRegion( index );
  mChanged();
  if ( fitted )
    message( QObject::tr( "已根据点云初始化棱台高程。右键选择相应表面后可独立微调。" ) );
}

bool RoofInteraction::canMoveRegionVertices() const
{
  if ( mAdjustingRegionIndex < 0 )
    return false;
  return !isRemainder( mRegions[mAdjustingRegionIndex].toMap() ) && !activeRegionShape().isGeosEqual( mFootprint );
}

QgsGeometry RoofInteraction::activeRegionShape() const
{
  return regionGeometry( mRegions[mAdjustingRegionIndex].toMap() );
}

std::optional<QgsPointXY> RoofInteraction::regionVertexAt( const QgsGeometry &shape, const QgsPointXY &mapPoint ) const
{
  const QgsMapSettings &settings = mCanvas->mapSettings();
  double nearest = 8.0 * settings.mapUnitsPerPixel();
  std::optional<QgsPointXY> found;
  auto vertices = shape.vertices();
  while ( vertices.hasNext() )
  {
    const QgsPointXY point( vertices.next() );
    const double distance = settings.layerToMapCoordinates( mLayer, point ).distance( mapPoint );
    if ( distance < nearest )
    {
      nearest = distance;
      found = point;
    }
  }
  return found;
}

std::optional<QgsPointXY> RoofInteraction::regionEdgeAt( const QgsGeometry &shape, const QgsPointXY &mapPoint ) const
{
  const QgsMapSettings &settings = mCanvas->mapSettings();
  const QgsPointXY point = settings.mapToLayerCoordinates( mLayer, mapPoint );
  QgsPointXY closest;
  int next = -1;
  if ( boundaryOf( shape ).closestSegmentWithContext( point, closest, next, nullptr, 0.0 ) >= 0.0
       && settings.layerToMapCoordinates( mLayer, closest ).distance( mapPoint ) <= 8.0 * settings.mapUnitsPerPixel() )
    return closest;
  return std::nullopt;
}

bool RoofInteraction::editRegionVertex( QgsMapMouseEvent *event )
{
  if ( !canMoveRegionVertices() )
    return false;
  mMovingVertex = regionVertexAt( activeRegionShape(), event->originalMapPoint() );
  mVertexPress.reset();
  mVertexPreview.reset();
  if ( mMovingVertex )
    mVertexPress = event->originalPixelPoint();
  updateOutline();
  return mMovingVertex.has_value();
}

bool RoofInteraction::doubleClick( QgsMapMouseEvent *event )
{
  if ( !mLayer || !mCanvas || event->button() != Qt::LeftButton || event->modifiers() != Qt::NoModifier )
    return false;
  if ( !mUi.drawRegionCheckBox->isChecked() || !canMoveRegionVertices() )
    return false;
  mVertexPress.reset();
  mVertexPreview.reset();
  mMovingVertex.reset();
  const QgsGeometry shape = activeRegionShape();
  const auto vertex = regionVertexAt( shape, event->originalMapPoint() );
  bool changed = false;
  if ( vertex )
  {
    QString failure;
    changed = modifyRegionVertex( VertexEdit::Remove, *vertex, {}, nullptr, &failure );
    if ( !changed )
      message( failure.isEmpty() ? QObject::tr( "无法删除此顶点。请检查区域轮廓和相邻分界。" ) : failure, Qgis::MessageLevel::Warning );
  }
  else if ( const auto edge = regionEdgeAt( shape, event->originalMapPoint() ) )
  {
    changed = modifyRegionVertex( VertexEdit::Insert, *edge );
    if ( changed )
      mMovingVertex = *edge;
    else
      message( QObject::tr( "无法在这条边上添加顶点。" ), Qgis::MessageLevel::Warning );
  }
  updateOutline();
  if ( changed )
    mChanged();
  return true;
}

void RoofInteraction::canvasEvent( QEvent *event )
{
  if ( !mCanvas || !mLayer || mFootprint.isEmpty() || !mUi.drawRegionCheckBox->isChecked() )
    return;
  switch ( event->type() )
  {
    case QEvent::MouseButtonPress:
    {
      const auto *mouse = static_cast<QMouseEvent *>( event );
      if ( mouse->button() == Qt::MiddleButton && mouse->modifiers() == Qt::NoModifier )
        mMiddlePress = mouse->pos();
      break;
    }
    case QEvent::MouseMove:
    {
      const auto *mouse = static_cast<QMouseEvent *>( event );
      if ( mMiddlePress && ( !mouse->buttons().testFlag( Qt::MiddleButton )
                            || ( mouse->pos() - *mMiddlePress ).manhattanLength() >= QApplication::startDragDistance() ) )
        mMiddlePress.reset();
      break;
    }
    case QEvent::MouseButtonRelease:
    {
      const auto *mouse = static_cast<QMouseEvent *>( event );
      if ( mouse->button() != Qt::MiddleButton || !mMiddlePress )
        break;
      const QPoint start = *mMiddlePress;
      mMiddlePress.reset();
      if ( mouse->modifiers() == Qt::NoModifier && ( mouse->pos() - start ).manhattanLength() < QApplication::startDragDistance() )
        switchRegion( mCanvas->getCoordinateTransform()->toMapCoordinates( start ) );
      break;
    }
    default:
      break;
  }
}

bool RoofInteraction::modifyRegionVertex( VertexEdit operation, const QgsPointXY &from, QgsPointXY to, QVariantList *preview, QString *failure )
{
  if ( failure )
    failure->clear();
  const auto reject = [&]( const QString &reason ) {
    if ( failure )
      *failure = reason;
    return false;
  };
  const int selectedIndexBeforeEdit = mAdjustingRegionIndex;
  const QVariantList &current = mRegions;
  const bool shared = isPartition( current[selectedIndexBeforeEdit] );
  const bool opening = isRoofOpening( current[selectedIndexBeforeEdit].toMap() );
  const double tolerance = geometryTolerance( mFootprint );
  const QgsGeometry fromPoint = QgsGeometry::fromPointXY( from );
  if ( shared && operation != VertexEdit::Insert )
  {
    const QgsGeometry boundary = boundaryOf( mFootprint );
    QgsPointXY closest;
    int next = -1;
    const double distance = boundary.closestSegmentWithContext( from, closest, next, nullptr, 0.0 );
    if ( distance >= 0.0 && distance <= tolerance * tolerance && next > 0 )
    {
      const QgsPointXY a( boundary.vertexAt( next - 1 ) ), b( boundary.vertexAt( next ) );
      if ( from.distance( a ) <= tolerance || from.distance( b ) <= tolerance )
        return reject( QObject::tr( "该点是建筑轮廓的原始转角。" ) );
      if ( operation == VertexEdit::Move )
      {
        const double t = segmentParameter( a, b, to );
        to = interpolate( a, b, t );
        if ( to.distance( a ) <= tolerance || to.distance( b ) <= tolerance )
          return reject( QObject::tr( "请将分区点留在这段建筑边的两端之间。" ) );
      }
    }
  }
  if ( operation == VertexEdit::Move && from.distance( to ) <= tolerance )
    return false;

  const double minimumArea = areaTolerance( mFootprint );
  const QgsGeometry selected = activeRegionShape();
  const QgsGeometry selectedBoundary = boundaryOf( selected );
  QgsVertexId collapsedRing;
  QgsGeometry selectedHole;
  QgsGeometry filledHole;
  if ( operation == VertexEdit::Remove )
  {
    int vertex, previous, next;
    double distance;
    selected.closestVertex( from, vertex, previous, next, distance );
    if ( vertex >= 0 && selected.vertexIdFromVertexNr( vertex, collapsedRing ) )
      selectedHole = regionInteriorRing( selected, collapsedRing );
    if ( !selectedHole.isEmpty() && selected.constGet()->vertexCount( collapsedRing.part, collapsedRing.ring ) <= 4 )
    {
      filledHole = selectedHole;
      if ( !mFootprint.contains( filledHole ) )
        return reject( QObject::tr( "此内环属于建筑轮廓，无法填平。" ) );
    }
  }
  QVector<int> filledRegions;
  QVariantList updated = current;
  QVector<QgsGeometry> editable( current.size() );
  QVector<QgsGeometry> removalLimits( current.size() );
  QVector<QgsMultiPointXY> seamEndpoints( current.size() );
  QVector<QgsGeometry> oldPartition;
  QVector<QgsGeometry> newPartition;
  QVector<QgsGeometry> oldAdjacent;
  QVector<QgsGeometry> newAdjacent;
  QVector<QPair<int, QgsGeometry>> movedSeams;
  for ( int index = 0; index < current.size(); ++index )
  {
    const QVariantMap entry = current[index].toMap();
    if ( isRemainder( entry ) )
      continue;
    if ( !shared && index != mAdjustingRegionIndex && ( opening || isRoofOpening( entry ) ) )
      continue;
    QgsGeometry shape = regionGeometry( entry );
    if ( shape.isEmpty() )
      continue;
    if ( !filledHole.isEmpty() && index != mAdjustingRegionIndex )
    {
      if ( !isRoofOpening( entry ) && sameRegionGeometry( filledHole, shape ) )
      {
        filledRegions.append( index );
        if ( shared && isPartition( current[index] ) )
          oldPartition.append( shape );
        continue;
      }
      if ( !shared )
        continue;
    }
    if ( shared != isPartition( current[index] ) )
      continue;
    if ( !shared && index != mAdjustingRegionIndex )
    {
      const QgsGeometry boundary = boundaryOf( shape );
      if ( boundary.distance( fromPoint ) > tolerance )
        continue;
      const QgsGeometry seam = selectedBoundary.intersection( boundary );
      const QgsGeometry overlap = selected.intersection( shape );
      if ( seam.isEmpty() || seam.length() <= tolerance || seam.distance( fromPoint ) > tolerance
           || overlap.isNull() || overlap.area() > minimumArea )
        continue;
      if ( operation == VertexEdit::Move )
      {
        movedSeams.append( qMakePair( index, movedSharedEdges( seam, from, to, tolerance, seamEndpoints[index] ) ) );
        seamEndpoints[mAdjustingRegionIndex] += seamEndpoints[index];
      }
    }
    if ( operation == VertexEdit::Remove && filledHole.isEmpty() && index != selectedIndexBeforeEdit
         && !opening && !isRoofOpening( entry ) && shape.boundingBox().intersects( fromPoint.boundingBox() ) )
    {
      if ( !selectedHole.isEmpty() && sameRegionGeometry( selectedHole, shape ) )
        removalLimits[index] = selected.combine( shape );
      else if ( selectedHole.isEmpty() )
      {
        int vertex, previous, next;
        double distance;
        shape.closestVertex( from, vertex, previous, next, distance );
        QgsVertexId id;
        if ( vertex >= 0 && distance <= tolerance * tolerance && shape.vertexIdFromVertexNr( vertex, id )
             && sameRegionGeometry( regionInteriorRing( shape, id ), selected ) )
          removalLimits[selectedIndexBeforeEdit] = shape.combine( selected );
      }
    }
    editable[index] = std::move( shape );
  }

  double partitionArea = 0.0;
  bool changed = false;
  for ( int index = 0; index < editable.size(); ++index )
  {
    QgsGeometry shape = editable[index];
    if ( shape.isEmpty() )
      continue;
    const QgsGeometry originalShape = shape;
    QVariantMap entry = current[index].toMap();
    const bool touches = boundaryOf( shape ).distance( fromPoint ) <= tolerance;
    if ( shared )
      oldPartition.append( shape );
    else
      oldAdjacent.append( shape );
    bool changedShape = false;
    if ( touches && ( filledHole.isEmpty() || index == mAdjustingRegionIndex ) )
    {
      int vertex, previous, next;
      double distance;
      // Keep the unmoved end of each shared segment fixed, even on an older outline with no vertex there.
      for ( const QgsPointXY &endpoint : std::as_const( seamEndpoints[index] ) )
      {
        shape.closestVertex( endpoint, vertex, previous, next, distance );
        if ( ( vertex < 0 || distance > tolerance * tolerance ) && !shape.addTopologicalPoint( QgsPoint( endpoint ), tolerance ) )
          return reject( QObject::tr( "无法固定相邻区域共边的另一端。" ) );
      }
      shape.closestVertex( from, vertex, previous, next, distance );
      const bool hasVertex = vertex >= 0 && distance <= tolerance * tolerance;
      if ( operation == VertexEdit::Insert && !hasVertex )
      {
        if ( !shape.addTopologicalPoint( QgsPoint( from ), tolerance ) )
          return false;
        changedShape = true;
      }
      else if ( operation == VertexEdit::Remove && hasVertex )
      {
        if ( !filledHole.isEmpty() )
        {
          if ( !shape.deleteRing( collapsedRing.ring, collapsedRing.part ) )
            return reject( QObject::tr( "无法移除该区域的内环。" ) );
          if ( shape.isMultipart() && !shape.isGeosValid() )
            shape = polygonalPart( selected.combine( filledHole ) );
        }
        else
        {
          QgsVertexId id;
          if ( !shape.vertexIdFromVertexNr( vertex, id ) )
            return false;
          if ( shape.constGet()->vertexCount( id.part, id.ring ) <= 4 )
            return reject( QObject::tr( "删除后该边界将不足三个顶点。" ) );
          if ( !shape.deleteVertex( vertex ) )
            return false;
        }
        changedShape = true;
      }
      else if ( operation == VertexEdit::Move )
      {
        // A T-junction may be a vertex only on the smaller neighboring region.
        if ( !hasVertex )
        {
          if ( !shape.addTopologicalPoint( QgsPoint( from ), tolerance ) )
            return reject( QObject::tr( "无法在相邻区域的共边上同步这个顶点。" ) );
          shape.closestVertex( from, vertex, previous, next, distance );
        }
        if ( vertex < 0 || !shape.moveVertex( to.x(), to.y(), vertex ) )
          return reject( QObject::tr( "无法更新这个顶点。" ) );
        changedShape = true;
      }
    }
    if ( changedShape )
    {
      if ( operation != VertexEdit::Insert && !shape.isGeosValid() )
        shape = repairEditedRegion( shape, originalShape, minimumArea );
      if ( !shape.isEmpty() && !removalLimits[index].isEmpty() )
        shape = polygonalPart( shape.intersection( removalLimits[index] ) );
      if ( !shape.isGeosValid() || shape.area() <= 0.0 )
        return reject( operation == VertexEdit::Remove
                       ? QObject::tr( "删点后无法形成有效的区域边界。" )
                       : QObject::tr( "这个位置无法形成有效的区域边界。" ) );
      const QgsGeometry outside = shape.difference( mFootprint );
      if ( outside.isNull() || outside.area() > minimumArea )
        return reject( QObject::tr( "编辑后区域超出建筑轮廓。" ) );

      const QgsGeometry ridge = storedGeometry( entry, QStringLiteral( "ridge" ) );
      if ( !ridge.isEmpty() && !entry.contains( QStringLiteral( "ridge_support" ) ) )
      {
        RoofPatch candidate{ shape, {}, 0.0, {}, {}, {} };
        try
        {
          if ( !addRidgeFacets( candidate, shape, ridge.asPolyline(), entry.value( QStringLiteral( "ridge_lift" ) ).toDouble(),
                                storedRidgeType( entry ), storedGableWidths( entry ) ) )
            return reject( QObject::tr( "编辑后现有屋脊与区域边界无法成坡。" ) );
        }
        catch ( const QgsNotSupportedException & )
        {
          return reject( QObject::tr( "编辑后现有屋脊与区域边界无法成坡。" ) );
        }
      }
      if ( entry.contains( QStringLiteral( "frustum_top" ) ) && !entry.contains( QStringLiteral( "frustum_support" ) ) )
      {
        RoofPatch candidate{ shape, {}, 0.0, {}, {}, {} };
        if ( !addFrustumFacets( candidate, shape, storedGeometry( entry, QStringLiteral( "frustum_top" ) ),
                                entry.value( QStringLiteral( "frustum_lift" ) ).toDouble() ) )
          return reject( QObject::tr( "编辑后棱台上表面无法与下边界连接。" ) );
      }
      entry.insert( QStringLiteral( "wkb" ), geometryValue( shape ) );
      entry.remove( QStringLiteral( "automatic_preview" ) );
      updated[index] = entry;
      changed = true;
    }
    if ( shared )
    {
      newPartition.append( shape );
      partitionArea += shape.area();
    }
    else
      newAdjacent.append( shape );
  }
  if ( !changed )
    return false;
  if ( shared )
  {
    if ( !filledHole.isEmpty() )
      oldPartition.append( filledHole );
    const QgsGeometry original = QgsGeometry::unaryUnion( oldPartition );
    const QgsGeometry revised = QgsGeometry::unaryUnion( newPartition );
    const QgsGeometry change = original.symDifference( revised );
    if ( change.isNull() || change.area() > minimumArea || partitionArea - revised.area() > minimumArea )
      return reject( QObject::tr( "此编辑会改变分割区域的覆盖范围，或让分区相互重叠。" ) );
  }
  else if ( operation == VertexEdit::Move && !movedSeams.isEmpty() )
  {
    // A common corner may sit at the end of a seam, where an exposed edge is free to move.
    const QgsGeometry revisedSelected = regionGeometry( updated[mAdjustingRegionIndex].toMap() );
    const QgsGeometry selectedBuffer = boundaryOf( revisedSelected ).buffer( 4.0 * tolerance, 4 );
    for ( const auto &seam : std::as_const( movedSeams ) )
    {
      const QgsGeometry neighbor = regionGeometry( updated[seam.first].toMap() );
      const QgsGeometry expected = seam.second;
      const QgsGeometry missingOnSelected = expected.difference( selectedBuffer );
      const QgsGeometry missingOnNeighbor = expected.difference( boundaryOf( neighbor ).buffer( 4.0 * tolerance, 4 ) );
      if ( expected.isEmpty() || missingOnSelected.isNull() || missingOnNeighbor.isNull()
           || missingOnSelected.length() > 8.0 * tolerance || missingOnNeighbor.length() > 8.0 * tolerance )
        return reject( QObject::tr( "移动后相邻区域的共边无法对齐。" ) );
    }
    for ( int a = 0; a < newAdjacent.size(); ++a )
      for ( int b = 0; b < a; ++b )
      {
        const QgsGeometry overlap = newAdjacent[a].intersection( newAdjacent[b] );
        if ( overlap.isNull() || ( overlap.area() > minimumArea && oldAdjacent[a].intersection( oldAdjacent[b] ).area() <= minimumArea ) )
          return reject( QObject::tr( "移动后原来相邻的区域会产生重叠。" ) );
      }
  }
  else if ( newAdjacent.size() > 1 )
  {
    const QgsGeometry original = QgsGeometry::unaryUnion( oldAdjacent );
    const QgsGeometry revised = QgsGeometry::unaryUnion( newAdjacent );
    const QgsGeometry change = original.symDifference( revised );
    if ( change.isNull() || change.area() > minimumArea )
      return reject( QObject::tr( "此编辑会改变相邻区域的覆盖范围。" ) );
    double area = 0.0;
    for ( const QgsGeometry &part : std::as_const( newAdjacent ) )
      area += part.area();
    if ( area - revised.area() > minimumArea )
      return reject( QObject::tr( "此编辑会让相邻区域重叠。" ) );
  }

  const QgsGeometry shape = regionGeometry( updated[mAdjustingRegionIndex].toMap() );
  const QgsGeometry clipped = polygonalPart( mFootprint.intersection( shape ) );
  if ( clipped.isEmpty() )
    return reject( QObject::tr( "编辑后区域在建筑轮廓内没有有效面积。" ) );
  if ( preview )
  {
    updateRemainder( mFootprint, updated );
    *preview = std::move( updated );
    return true;
  }
  int selectedIndex = mAdjustingRegionIndex;
  QSet<QString> dismissed;
  if ( !filledHole.isEmpty() )
  {
    dismissed.insert( geometryValue( filledHole ) );
    for ( auto it = filledRegions.crbegin(); it != filledRegions.crend(); ++it )
    {
      const QString source = updated.at( *it ).toMap().value( QStringLiteral( "detected_source" ) ).toString();
      if ( !source.isEmpty() )
        dismissed.insert( source );
      updated.removeAt( *it );
      if ( *it < mAdjustingRegionIndex )
        --selectedIndex;
    }
  }
  mAdjustingRegion = clipped;
  setRegions( std::move( updated ) );
  mAdjustingRegionIndex = selectedIndex;
  mDismissedDetectedRegions.unite( dismissed );
  updateRegionBoundaries();
  updateStoredRidges();
  return true;
}

QgsPointXY RoofInteraction::regionDragTarget( QgsMapMouseEvent *event, const QgsPointXY &from ) const
{
  const QgsMapSettings &settings = mCanvas->mapSettings();
  const QgsPointXY cursor = event->originalMapPoint();
  if ( event->modifiers().testFlag( Qt::ControlModifier ) )
    return settings.mapToLayerCoordinates( mLayer, cursor );

  const double snapDistance = 8.0 * settings.mapUnitsPerPixel();
  const double layerTolerance = geometryTolerance( mFootprint );
  const int footprintPaths = boundaryOf( mFootprint ).asGeometryCollection().size();
  const QgsMultiPolylineXY mapPaths = mMapRegionBoundary.asMultiPolyline();
  double vertexDistance = snapDistance;
  double edgeDistance = snapDistance;
  std::optional<QgsPointXY> vertex, edge;
  for ( int part = 0; part < std::min( mapPaths.size(), mBoundaryPaths.size() ); ++part )
  {
    const QgsPolylineXY &path = mBoundaryPaths[part];
    const QgsPolylineXY &mapPath = mapPaths[part];
    for ( int i = 1; i < std::min( path.size(), mapPath.size() ); ++i )
    {
      const QgsPointXY &a = path[i - 1], &b = path[i];
      if ( a == b || mapPath[i - 1] == mapPath[i] )
        continue;
      // Edges incident to the dragged point move with it. The building outline is fixed.
      if ( part >= footprintPaths && interpolate( a, b, segmentParameter( a, b, from ) ).distance( from ) <= layerTolerance )
        continue;
      for ( int endpoint : { i - 1, i } )
      {
        const double distance = mapPath[endpoint].distance( cursor );
        if ( distance <= vertexDistance && path[endpoint].distance( from ) > layerTolerance )
        {
          vertexDistance = distance;
          vertex = path[endpoint];
        }
      }
      const double t = segmentParameter( mapPath[i - 1], mapPath[i], cursor );
      const double distance = interpolate( mapPath[i - 1], mapPath[i], t ).distance( cursor );
      if ( distance <= edgeDistance )
      {
        const QgsPointXY point = interpolate( a, b, t );
        if ( point.distance( from ) > layerTolerance )
        {
          edgeDistance = distance;
          edge = point;
        }
      }
    }
  }
  if ( vertex )
    return *vertex;
  if ( edge )
    return *edge;
  return settings.mapToLayerCoordinates( mLayer, event->snapPoint() );
}

RoofInteraction::RegionPoint RoofInteraction::regionPoint( QgsMapMouseEvent *event ) const
{
  const QgsMapSettings &settings = mCanvas->mapSettings();
  if ( !mMapRegionBoundary.isEmpty() && !event->modifiers().testFlag( Qt::ControlModifier ) )
  {
    QgsPointXY closest;
    int vertex = -1;
    const double tolerance = 8.0 * settings.mapUnitsPerPixel();
    const double distance = mMapRegionBoundary.closestSegmentWithContext( event->originalMapPoint(), closest, vertex, nullptr, 0.0 );
    if ( vertex > 0 && distance >= 0.0 && distance <= tolerance * tolerance )
    {
      const QgsPointXY candidate = settings.mapToLayerCoordinates( mLayer, closest );
      const QgsPointXY a( mRegionBoundary.vertexAt( vertex - 1 ) );
      const QgsPointXY b( mRegionBoundary.vertexAt( vertex ) );
      const double startDistance = QgsPointXY( mMapRegionBoundary.vertexAt( vertex - 1 ) ).distance( event->originalMapPoint() );
      const double endDistance = QgsPointXY( mMapRegionBoundary.vertexAt( vertex ) ).distance( event->originalMapPoint() );
      if ( std::min( startDistance, endDistance ) <= tolerance )
        return { startDistance <= endDistance ? a : b, vertex };
      return { a == b ? a : interpolate( a, b, segmentParameter( a, b, candidate ) ), vertex };
    }
  }
  return { settings.mapToLayerCoordinates( mLayer, event->snapPoint() ) };
}

QVector<RoofInteraction::RegionPoint> RoofInteraction::traceSelectedSegment( const RegionPoint &cursor ) const
{
  if ( cursor.boundaryVertex <= 0 )
    return {};
  RegionPoint start{ QgsPointXY( mRegionBoundary.vertexAt( cursor.boundaryVertex - 1 ) ), cursor.boundaryVertex, true };
  RegionPoint end{ QgsPointXY( mRegionBoundary.vertexAt( cursor.boundaryVertex ) ), cursor.boundaryVertex, true };
  if ( start.point == end.point )
    return {};
  const QgsPointXY anchor = mVertices.isEmpty() ? cursor.point : mVertices.last().point;
  if ( anchor.distance( end.point ) < anchor.distance( start.point ) )
    std::swap( start, end );
  end.intermediate = false;
  if ( mVertices.isEmpty() )
    return { start, end };

  const RegionPoint &last = mVertices.last();
  if ( last.point == start.point )
    return { end };
  const double position = segmentParameter( start.point, end.point, last.point );
  if ( last.point.distance( interpolate( start.point, end.point, position ) ) <= geometryTolerance( mFootprint ) )
    return { end };

  QVector<RegionPoint> trace = traceBoundary( last, start );
  if ( trace.size() >= 2 && trace[trace.size() - 2].point == end.point )
  {
    trace.last().intermediate = false;
    return trace;
  }
  if ( trace.isEmpty() )
    trace.append( start );
  trace.append( end );
  return trace;
}

QVector<RoofInteraction::RegionPoint> RoofInteraction::traceBoundary( const RegionPoint &from, const RegionPoint &to ) const
{
  if ( from.boundaryVertex < 0 || to.boundaryVertex < 0 || from.point == to.point )
    return {};
  const double epsilon = geometryTolerance( mFootprint );
  double shortest = std::numeric_limits<double>::max();
  QVector<RegionPoint> trace;
  for ( int part = 0; part < mBoundaryPaths.size(); ++part )
  {
    const QgsPolylineXY &path = mBoundaryPaths[part];
    if ( path.size() < 2 )
      continue;
    QVector<double> offsets{ 0.0 };
    std::array<double, 2> distances{ epsilon, epsilon }, positions{ -1.0, -1.0 };
    const std::array<QgsPointXY, 2> endpoints{ from.point, to.point };
    for ( int i = 1; i < path.size(); ++i )
    {
      const double length = path[i - 1].distance( path[i] );
      offsets.append( offsets.last() + length );
      if ( length <= 0.0 )
        continue;
      for ( int end : { 0, 1 } )
      {
        const double t = segmentParameter( path[i - 1], path[i], endpoints[end] );
        const double distance = interpolate( path[i - 1], path[i], t ).distance( endpoints[end] );
        if ( distance <= distances[end] )
        {
          distances[end] = distance;
          positions[end] = offsets[i - 1] + t * length;
        }
      }
    }
    if ( positions[0] < 0.0 || positions[1] < 0.0 )
      continue;
    const bool closed = path.first() == path.last();
    const double span = positions[1] - positions[0];
    double distance = std::abs( span );
    int direction = span < 0.0 ? -1 : 1;
    if ( closed && distance > offsets.last() * 0.5 )
    {
      distance = offsets.last() - distance;
      direction *= -1;
    }
    if ( distance <= epsilon || distance >= shortest )
      continue;
    shortest = distance;
    QVector<QPair<double, int>> between;
    for ( int i = 0; i < path.size() - ( closed ? 1 : 0 ); ++i )
    {
      double walked = direction * ( offsets[i] - positions[0] );
      if ( closed && walked < 0.0 )
        walked += offsets.last();
      if ( walked > epsilon && walked < distance - epsilon )
        between.append( { walked, i } );
    }
    std::sort( between.begin(), between.end() );
    trace.clear();
    for ( const auto &entry : std::as_const( between ) )
    {
      const int vertex = mRegionBoundary.vertexNrFromVertexId( QgsVertexId( part, 0, entry.second ) );
      trace.append( { path[entry.second], vertex, true } );
    }
    trace.append( to );
  }
  return trace;
}

bool RoofInteraction::splitRegions( const QgsPolylineXY &vertices )
{
  const QgsGeometry line = QgsGeometry::fromPolylineXY( vertices );
  if ( !line.isSimple() )
    return false;
  QgsPointSequence cut;
  cut.reserve( vertices.size() );
  for ( const QgsPointXY &vertex : vertices )
    cut.append( QgsPoint( vertex ) );

  // Use the existing footprint region to seed the partition when available.
  QVariantList current = mRegions;
  QVariantList partitions;
  int baseIndex = -1;
  for ( int index = 0; index < current.size(); ++index )
  {
    if ( isPartition( current[index] ) )
      partitions.append( current[index] );
    else if ( isWholeRegion( mFootprint, current[index].toMap() ) )
      baseIndex = index;
  }
  const auto remaining = uncoveredRegion( mFootprint, partitions );
  if ( !remaining )
    return false;
  const double minimumArea = areaTolerance( mFootprint );
  if ( remaining->area() > minimumArea )
  {
    QVariantMap region = baseIndex >= 0 ? current[baseIndex].toMap() : regionValue( mFootprint, mBaseHeight );
    region.insert( QStringLiteral( "partition" ), true );
    if ( partitions.isEmpty() && baseIndex >= 0 )
      current[baseIndex] = region;
    else
    {
      preserveRoofSupport( region );
      QVector<QgsGeometry> gaps;
      for ( const QgsGeometry &part : remaining->asGeometryCollection() )
      {
        if ( part.area() > minimumArea )
          gaps.append( part );
      }
      if ( !gaps.isEmpty() )
      {
        region.insert( QStringLiteral( "wkb" ), geometryValue( QgsGeometry::collectGeometry( gaps ) ) );
        current.insert( baseIndex + 1, region );
      }
    }
  }

  QVariantList result;
  bool split = false;
  for ( const QVariant &value : std::as_const( current ) )
  {
    QVariantMap region = value.toMap();
    if ( isRemainder( region ) || isRoofOpening( region ) )
    {
      result.append( value );
      continue;
    }
    const QgsGeometry outline = regionGeometry( region );
    if ( !isPartition( value ) )
    {
      const QgsGeometry boundary = outline.isEmpty() ? QgsGeometry() : boundaryOf( outline );
      const double tolerance = geometryTolerance( mFootprint );
      if ( boundary.isEmpty() || boundary.distance( QgsGeometry::fromPointXY( vertices.first() ) ) > tolerance
           || boundary.distance( QgsGeometry::fromPointXY( vertices.last() ) ) > tolerance )
      {
        result.append( value );
        continue;
      }
    }
    // The existing slopes are clipped to each child of the cut.
    preserveRoofSupport( region );

    QVariantList children;
    bool regionSplit = false;
    for ( QgsGeometry part : outline.asGeometryCollection() )
    {
      QVector<QgsGeometry> pieces;
      if ( line.boundingBox().intersects( part.boundingBox() ) )
      {
        QgsPointSequence topologyPoints;
        const Qgis::GeometryOperationResult status = part.splitGeometry( cut, pieces, false, topologyPoints );
        if ( status != Qgis::GeometryOperationResult::Success && status != Qgis::GeometryOperationResult::NothingHappened )
          return false;
        regionSplit |= status == Qgis::GeometryOperationResult::Success;
      }
      pieces.prepend( part );
      for ( const QgsGeometry &piece : std::as_const( pieces ) )
      {
        QVariantMap child = region;
        child.insert( QStringLiteral( "wkb" ), geometryValue( piece ) );
        child.remove( QStringLiteral( "automatic_preview" ) );
        children.append( child );
      }
    }
    split |= regionSplit;
    if ( regionSplit )
      result += children;
    else
      result.append( value );
  }
  return split && setRegions( std::move( result ) );
}

void RoofInteraction::updateInteriorRegions()
{
  mInteriorRegions.clear();
  QVariantList openings;
  QVector<QgsGeometry> knownRegions;
  QSet<QString> adoptedSources;
  for ( const QVariant &value : std::as_const( mRegions ) )
  {
    const QVariantMap entry = value.toMap();
    const QString source = entry.value( QStringLiteral( "detected_source" ) ).toString();
    if ( !source.isEmpty() )
      adoptedSources.insert( source );
    if ( isRoofOpening( entry ) )
      openings.append( value );
    else if ( !isRemainder( entry ) )
      knownRegions.append( regionGeometry( entry ) );
  }
  for ( const QVariant &value : std::as_const( mDetectedRegions ) )
    knownRegions.append( regionGeometry( value.toMap() ) );

  const double minimumArea = areaTolerance( mFootprint );
  for ( const QVariantList *regions : { &mRegions, &mDetectedRegions } )
    for ( const QVariant &value : *regions )
    {
      const QVariantMap entry = value.toMap();
      if ( isRemainder( entry ) || isRoofOpening( entry ) )
        continue;
      if ( regions == &mDetectedRegions && ( adoptedSources.contains( entry.value( QStringLiteral( "detected_source" ) ).toString() )
                                             || isDismissedDetectedRegion( entry ) ) )
        continue;
      const QgsGeometry owner = regionGeometry( entry );
      const QgsMultiPolygonXY parts = owner.isMultipart() ? owner.asMultiPolygon() : QgsMultiPolygonXY{ owner.asPolygon() };
      for ( const QgsPolygonXY &part : parts )
        for ( int i = 1; i < part.size(); ++i )
        {
          QgsGeometry hole = QgsGeometry::fromPolygonXY( { part[i] } );
          if ( hole.area() <= minimumArea || !mFootprint.contains( hole ) )
            continue;
          if ( parts.size() > 1 )
            hole = polygonalPart( hole.difference( owner ) );
          const auto available = uncoveredRegion( std::move( hole ), openings );
          if ( !available || available->area() <= minimumArea || !available->isGeosValid()
               || std::any_of( knownRegions.cbegin(), knownRegions.cend(), [&]( const QgsGeometry &known ) {
                    return sameRegionGeometry( known, *available );
                  } ) )
            continue;
          // Adjacent insets share one ring in the parent. Do not offer that
          // ring as another editable roof when those insets already fill it.
          QgsGeometry unclaimed = *available;
          for ( const auto &known : std::as_const( knownRegions ) )
          {
            if ( unclaimed.isEmpty() )
              break;
            if ( !unclaimed.boundingBox().intersects( known.boundingBox() ) )
              continue;
            const auto rest = unclaimed.difference( known );
            if ( !rest.isNull() )
              unclaimed = rest;
          }
          if ( unclaimed.area() <= minimumArea )
            continue;
          const QgsGeometry outline = polygonalPart( *available );
          QVariantMap inner = regionValue( outline, mBaseHeight );
          inner.insert( QStringLiteral( "detected_source" ), QStringLiteral( "auto:inner:%1" ).arg( inner.value( QStringLiteral( "wkb" ) ).toString() ) );
          if ( isPartition( value ) )
            inner.insert( QStringLiteral( "partition" ), true );
          mInteriorRegions.append( std::move( inner ) );
          knownRegions.append( outline );
        }
    }
}

void RoofInteraction::updateRegionBoundaries()
{
  updateInteriorRegions();
  mBoundaryOutline.reset();
  mBoundaryHighlight.reset();
  mRegionBoundary = {};
  mMapRegionBoundary = {};
  mBoundaryPaths.clear();
  const bool drawingRegion = mUi.drawRegionCheckBox->isChecked();
  const bool hasBoundaries = !mRegions.isEmpty() || !mDetectedRegions.isEmpty();
  if ( !mRegionBoundariesVisible || !mCanvas || !mLayer || mFootprint.isEmpty()
       || ( !drawingRegion && !mUi.drawRidgeCheckBox->isChecked() && !hasBoundaries ) )
    return;

  QVector<QgsGeometry> lines;
  if ( drawingRegion || hasBoundaries )
    lines = boundaryOf( mFootprint ).asGeometryCollection();
  QSet<QString> shown;
  // An interior candidate reuses the owner's inner boundary and any opening edges.
  for ( const QVariantList *regions : { &mRegions, &mDetectedRegions } )
  {
    for ( const QVariant &value : *regions )
    {
      const QVariantMap entry = value.toMap();
      const QString key = entry.value( QStringLiteral( "wkb" ) ).toString();
      const QString source = entry.value( QStringLiteral( "detected_source" ) ).toString();
      if ( regions == &mRegions && !source.isEmpty() )
        shown.insert( source );
      if ( shown.contains( key )
           || ( regions == &mDetectedRegions && ( shown.contains( source ) || isDismissedDetectedRegion( entry ) ) ) )
        continue;
      shown.insert( key );
      const QgsGeometry region = regionGeometry( entry );
      if ( !region.isEmpty() && !region.isGeosEqual( mFootprint ) )
        lines += boundaryOf( region ).asGeometryCollection();
    }
  }
  mRegionBoundary = QgsGeometry::collectGeometry( lines );
  mBoundaryPaths = mRegionBoundary.asMultiPolyline();
  mMapRegionBoundary = mRegionBoundary;
  const QgsCoordinateTransform transform = mCanvas->mapSettings().layerTransform( mLayer );
  try
  {
    if ( transform.isValid() && mMapRegionBoundary.transform( transform ) != Qgis::GeometryOperationResult::Success )
      mMapRegionBoundary = {};
  }
  catch ( const QgsCsException & )
  {
    mMapRegionBoundary = {};
  }
  if ( mMapRegionBoundary.isEmpty() )
    return;
  mBoundaryOutline = std::make_unique<QgsRubberBand>( mCanvas, Qgis::GeometryType::Line );
  mBoundaryOutline->setStrokeColor( QColor( 0, 139, 190, 190 ) );
  mBoundaryOutline->setWidth( drawingRegion ? 1 : 2 );
  mBoundaryOutline->setLineStyle( Qt::DashLine );
  mBoundaryOutline->setToGeometry( mMapRegionBoundary, nullptr );
}

void RoofInteraction::highlightBoundary( int vertex )
{
  if ( vertex < 0 )
  {
    if ( mBoundaryHighlight )
      mBoundaryHighlight->hide();
    return;
  }
  if ( !mBoundaryHighlight )
  {
    mBoundaryHighlight = std::make_unique<QgsRubberBand>( mCanvas, Qgis::GeometryType::Line );
    mBoundaryHighlight->setStrokeColor( QColor( 0, 139, 190 ) );
    mBoundaryHighlight->setWidth( 3 );
  }
  const QgsPointXY a( mMapRegionBoundary.vertexAt( vertex - 1 ) );
  const QgsPointXY b( mMapRegionBoundary.vertexAt( vertex ) );
  mBoundaryHighlight->setToGeometry( QgsGeometry::fromPolylineXY( { a, b } ), nullptr );
}

void RoofInteraction::setRidgeDrawing( bool enabled )
{
  if ( !enabled )
  {
    cancelRidge();
    updateRegionBoundaries();
    return;
  }
  if ( mRegions.isEmpty() && !hasDetectedRegions() )
  {
    mUi.drawRidgeCheckBox->setChecked( false );
    message( QObject::tr( "请先绘制区域，或在区域绘制模式下按 Shift＋右键选择整个轮廓。" ), Qgis::MessageLevel::Warning );
    return;
  }
  const int selected = mAdjustingRegionIndex;
  if ( mUi.drawRegionCheckBox->isChecked() )
    mUi.drawRegionCheckBox->setChecked( false );
  else
    updateRegionBoundaries();
  if ( selected >= 0 && selectRidgeRegion( selected ) )
    updateRidgeOutline();
  if ( mCanvas )
    mCanvas->setFocus();
  message( QObject::tr( "左键画屋脊，右键或 Enter 完成并根据点云微调。两端贴边画双坡，内部两点画四面坡，可画一个折点。" ) );
}

void RoofInteraction::cancelRidge()
{
  const bool wasPreviewing = !mRidgeDragPreview.isEmpty();
  mRidgeDragPreview.clear();
  if ( mRidgeRegion >= 0 )
  {
    mOutline.reset();
    mVertexHandles.reset();
  }
  mRidgeVertices.clear();
  mAdjustingRidge = false;
  mRidgeType = RoofType::None;
  mRidgeSamples.clear();
  mGableWidths = {};
  mRidgeComponent = {};
  mRidgeDragStart.reset();
  mDraggedRidgeVertex = -1;
  mRidgeRegion = -1;
  mRidgeBoundary = {};
  mMapRidgeBoundary = {};
  mRidgeOutline.reset();
  updateDeleteRidgeButton();
  if ( wasPreviewing )
    notifyPreviewChanged();
}

QgsPointXY RoofInteraction::ridgePoint( QgsMapMouseEvent *event ) const
{
  const QgsMapSettings &settings = mCanvas->mapSettings();
  const QgsPointXY mapPoint = event->originalMapPoint();
  QgsPointXY closest;
  int nextVertex = -1;
  const double tolerance = 8.0 * settings.mapUnitsPerPixel();
  if ( !event->modifiers().testFlag( Qt::ControlModifier ) && !mMapRidgeBoundary.isEmpty() )
  {
    const double distance = mMapRidgeBoundary.closestSegmentWithContext( mapPoint, closest, nextVertex );
    if ( distance >= 0.0 && distance <= tolerance * tolerance )
    {
      const QgsPointXY candidate = settings.mapToLayerCoordinates( mLayer, closest );
      // Project again in layer coordinates so a snapped point lies on the stored outline.
      mRidgeBoundary.closestSegmentWithContext( candidate, closest, nextVertex, nullptr, 0.0 );
      return closest;
    }
  }
  return settings.mapToLayerCoordinates( mLayer, mapPoint );
}

bool RoofInteraction::pressRidge( QgsMapMouseEvent *event )
{
  if ( event->button() != Qt::LeftButton )
    return false;

  const QgsMapSettings &settings = mCanvas->mapSettings();
  const QgsPointXY mapPoint = event->originalMapPoint();
  if ( mAdjustingRidge || mRidgeVertices.isEmpty() )
  {
    const bool refit = event->modifiers().testFlag( Qt::ShiftModifier );
    const bool manual = event->modifiers().testFlag( Qt::AltModifier ) || event->modifiers().testFlag( Qt::ControlModifier );
    const int selected = !mAdjustingRidge ? mRidgeRegion : -1;
    const int hit = !refit && !manual && selected < 0 ? ridgeAt( mapPoint ) : -1;
    if ( hit >= 0 )
    {
      pickRidge( hit, event );
      return true;
    }

    const QgsGeometry point = QgsGeometry::fromPointXY( settings.mapToLayerCoordinates( mLayer, mapPoint ) );
    const double snapPixels = event->modifiers().testFlag( Qt::ControlModifier ) ? 0.0 : 8.0;
    int index = selected >= 0 ? selected : regionAt( mapPoint, -1, false, false );
    if ( index < 0 )
      index = adoptDetectedRegion( point, DetectedRegionHit::LocalSurface, snapPixels );
    if ( index < 0 && snapPixels > 0.0 )
    {
      double nearest = snapPixels * settings.mapUnitsPerPixel();
      for ( int regionIndex = mRegions.size() - 1; regionIndex >= 0; --regionIndex )
      {
        const QVariantMap entry = mRegions[regionIndex].toMap();
        if ( isRoofOpening( entry ) )
          continue;
        const QgsGeometry region = regionGeometry( entry );
        if ( region.isEmpty() )
          continue;
        QgsPointXY closest;
        int next = -1;
        if ( boundaryOf( region ).closestSegmentWithContext( point.asPoint(), closest, next ) < 0.0 )
          continue;
        const double distance = settings.layerToMapCoordinates( mLayer, closest ).distance( mapPoint );
        if ( distance < nearest )
        {
          index = regionIndex;
          nearest = distance;
        }
      }
    }
    if ( index < 0 )
      index = regionAt( mapPoint, -1, true, false );
    if ( index < 0 )
      index = adoptDetectedRegion( point, DetectedRegionHit::Surface, snapPixels );
    if ( index >= 0 && mAdjustingRidge && !refit && !manual )
    {
      mUi.drawRegionCheckBox->setChecked( true );
      selectRegion( index );
      editRegionVertex( event );
      return true;
    }
    if ( !selectRidgeRegion( index ) )
    {
      message( QObject::tr( "请在绘制区域内或边界附近落下第一点。" ), Qgis::MessageLevel::Warning );
      return true;
    }

    const QVariantMap region = mRegions[mRidgeRegion].toMap();
    if ( !manual && restoreRidge() )
    {
      if ( refit && !region.contains( QStringLiteral( "ridge_support" ) ) )
      {
        QgsPolylineXY ridge = mRidgeVertices;
        double eave = mUi.eavesElevationSpinBox->value(), lift = mUi.roofLiftHeightSpinBox->value();
        QVector<BuildingRoof::RoofSample> samples;
        GableSideWidths widths{};
        if ( fitDrawnRidge( mRidgeComponent, mRidgeType, ridge, eave, lift, samples, widths ) )
          previewRidge( std::move( ridge ), mRidgeComponent, mRidgeType, eave, lift, std::move( samples ), widths );
        else
          message( QObject::tr( "当前点云无法拟合这条屋脊。" ), Qgis::MessageLevel::Warning );
      }
      return true;
    }
    if ( refit && !manual )
    {
      cancelRidge();
      message( QObject::tr( "请先用左键画屋脊，完成后会根据点云拟合。" ) );
      return true;
    }
    mUi.eavesElevationSpinBox->setValue( region.value( QStringLiteral( "height" ) ).toDouble() );
    mUi.roofLiftHeightSpinBox->setValue( region.value( QStringLiteral( "ridge_lift" ), 1.0 ).toDouble() );
  }

  if ( mRidgeVertices.size() >= 3 )
  {
    message( QObject::tr( "屋脊最多三个点。右键完成，退格可撤回上一点。" ) );
    return true;
  }

  const QgsPointXY point = ridgePoint( event );
  const QgsGeometry region = regionGeometry( mRegions[mRidgeRegion].toMap() );
  if ( region.distance( QgsGeometry::fromPointXY( point ) ) > geometryTolerance( region ) )
  {
    message( QObject::tr( "屋脊顶点必须位于所选区域内。" ), Qgis::MessageLevel::Warning );
    return true;
  }
  if ( mRidgeVertices.isEmpty() || point.distance( mRidgeVertices.last() ) > geometryTolerance( region ) )
    mRidgeVertices.append( point );
  updateRidgeOutline();
  return true;
}

void RoofInteraction::pickRidge( int index, QgsMapMouseEvent *event )
{
  mUi.drawRidgeCheckBox->setChecked( true );
  if ( ( index == mRidgeRegion && mAdjustingRidge ) || ( selectRidgeRegion( index ) && restoreRidge() ) )
  {
    startRidgeDrag( event );
    return;
  }
  // A stored ridge may no longer fit a modified outline. Select the region so it can still be removed.
  mUi.drawRegionCheckBox->setChecked( true );
  selectRegion( index );
}

bool RoofInteraction::selectRidgeRegion( int index )
{
  cancelRidge();
  if ( index < 0 || index >= mRegions.size() )
    return false;
  const QVariantMap entry = mRegions[index].toMap();
  if ( isRoofOpening( entry ) )
    return false;
  const QgsGeometry region = regionGeometry( entry );
  if ( region.isEmpty() )
    return false;
  QgsGeometry boundary = boundaryOf( region );
  QgsGeometry mapBoundary = boundary;
  const QgsCoordinateTransform transform = mCanvas->mapSettings().layerTransform( mLayer );
  try
  {
    if ( transform.isValid() && mapBoundary.transform( transform ) != Qgis::GeometryOperationResult::Success )
      return false;
  }
  catch ( const QgsCsException & )
  {
    return false;
  }
  mRidgeRegion = index;
  mRidgeBoundary = std::move( boundary );
  mMapRidgeBoundary = std::move( mapBoundary );
  return true;
}

QgsGeometry RoofInteraction::visibleRidge( int index ) const
{
  const QVariantMap region = mRegions[index].toMap();
  if ( isRoofOpening( region ) )
    return {};
  const QgsGeometry line = storedGeometry( region, QStringLiteral( "ridge" ) );
  if ( line.isEmpty() )
    return {};
  QgsGeometry visible = line.intersection( regionGeometry( region ) );
  for ( const QVariant &value : mRegions )
  {
    const QVariantMap entry = value.toMap();
    if ( isRoofOpening( entry ) && !visible.isEmpty() )
      visible = visible.difference( regionGeometry( entry ) );
  }
  return visible;
}

int RoofInteraction::ridgeAt( const QgsPointXY &mapPoint ) const
{
  const auto &settings = mCanvas->mapSettings();
  const QgsCoordinateTransform transform = settings.layerTransform( mLayer );
  const double tolerance = 8.0 * settings.mapUnitsPerPixel();
  double nearest = tolerance * tolerance;
  int found = -1;
  for ( int index = 0; index < mRegions.size(); ++index )
  {
    QgsGeometry ridge = visibleRidge( index );
    if ( ridge.isEmpty() )
      continue;
    try
    {
      if ( transform.isValid() && ridge.transform( transform ) != Qgis::GeometryOperationResult::Success )
        continue;
    }
    catch ( const QgsCsException & )
    {
      continue;
    }
    QgsPointXY closest;
    int next = -1;
    const double distance = ridge.closestSegmentWithContext( mapPoint, closest, next );
    if ( distance >= 0.0 && distance < nearest )
    {
      nearest = distance;
      found = index;
    }
  }
  return found;
}

void RoofInteraction::updateStoredRidges()
{
  mStoredRidgeOutline.reset();
  if ( !mCanvas || !mLayer )
    return;
  for ( int index = 0; index < mRegions.size(); ++index )
  {
    const QgsGeometry ridge = visibleRidge( index );
    if ( ridge.type() != Qgis::GeometryType::Line || ridge.isEmpty() )
      continue;
    if ( !mStoredRidgeOutline )
    {
      mStoredRidgeOutline = std::make_unique<QgsRubberBand>( mCanvas, Qgis::GeometryType::Line );
      mStoredRidgeOutline->setWidth( 2 );
      mStoredRidgeOutline->setStrokeColor( QColor( 155, 94, 62 ) );
      mStoredRidgeOutline->setZValue( mStoredRidgeOutline->zValue() - 1 );
    }
    mStoredRidgeOutline->addGeometry( ridge, mLayer );
  }
}

bool RoofInteraction::restoreRidge()
{
  const QVariantMap region = mRegions[mRidgeRegion].toMap();
  const QgsPolylineXY ridge = storedGeometry( region, QStringLiteral( "ridge" ) ).asPolyline();
  if ( ridge.size() < 2 )
    return false;
  const QgsGeometry support = storedGeometry( region, QStringLiteral( "ridge_support" ) );
  const QgsGeometry component = ridgeComponent( support.isEmpty() ? regionGeometry( region ) : support, ridge );
  if ( component.isEmpty() )
    return false;
  RoofType type = storedRidgeType( region );
  if ( type == RoofType::None )
    type = ridgeTypeForGeometry( component, ridge );
  RoofPatch patch{ component, {}, 0.0, {}, {}, {} };
  const double lift = region.value( QStringLiteral( "ridge_lift" ) ).toDouble();
  const auto widths = storedGableWidths( region );
  if ( lift <= 0.0 || !makeRidgePreview( patch, component, ridge, type, widths ) )
    return false;
  mRidgeVertices = ridge;
  mRidgeComponent = component;
  mRidgeType = type;
  mGableWidths = widths;
  mAdjustingRidge = true;
  setRidgeHeights( region.value( QStringLiteral( "height" ) ).toDouble(), lift );
  updateRidgeOutline();
  updateDeleteRidgeButton();
  if ( !support.isEmpty() )
    message( QObject::tr( "这条屋脊来自分区前的坡面。可用滚轮调抬升、Delete 删除，或按 Alt＋左键为当前分区重画。" ) );
  return true;
}

QVector<BuildingRoof::RoofSample> RoofInteraction::collectRidgeSamples( const QgsGeometry &component ) const
{
  const QString cloudId = mUi.pointCloudComboBox->currentData().toString();
  auto *cloud = qobject_cast<QgsPointCloudLayer *>( QgsProject::instance()->mapLayer( cloudId ) );
  if ( !cloud )
    return {};
  QgsGeometry sampleArea = component;
  if ( sampleArea.isEmpty() )
    return {};

  try
  {
    const QgsCoordinateTransform toCloud( mLayer->crs(), cloud->crs(), QgsProject::instance() );
    if ( toCloud.isValid() && sampleArea.transform( toCloud ) != Qgis::GeometryOperationResult::Success )
      return {};
    bool complete = false;
    auto samples = RoofModelPipeline::collectSamples( sampleArea, cloudId, &complete );
    if ( !complete )
      return {};
    if ( toCloud.isValid() && !toCloud.isShortCircuited() )
    {
      for ( auto &sample : samples )
      {
        const QgsPointXY xy = toCloud.transform( QgsPointXY( sample.point ), Qgis::TransformDirection::Reverse );
        sample.point = QgsPoint( xy.x(), xy.y(), sample.point.z() );
      }
    }
    return samples;
  }
  catch ( const QgsCsException & )
  {
    return {};
  }
}

bool RoofInteraction::fitDrawnRidge( const QgsGeometry &component, RoofType type, QgsPolylineXY &ridge,
                                     double &eave, double &lift, QVector<BuildingRoof::RoofSample> &samples,
                                     GableSideWidths &widths ) const
{
  QgsGeometry sampleArea = component;
  bool useOutlineEaves = false;
  if ( type == RoofType::Gabled && isWholeRegion( mFootprint, mRegions[mRidgeRegion].toMap() ) )
  {
    const auto mainRoofArea = remainingRoofArea( mFootprint, mRegions );
    if ( !mainRoofArea )
      return false;
    // Fit the main roof from its exposed points, keeping its eaves on the full outline.
    useOutlineEaves = !mainRoofArea->isGeosEqual( mFootprint );
    if ( useOutlineEaves )
      sampleArea = polygonalPart( component.intersection( *mainRoofArea ) );
  }
  samples = collectRidgeSamples( sampleArea );
  if ( samples.size() < 12 )
    return false;

  BuildingRoof::RidgePrediction prediction;
  if ( !useOutlineEaves )
  {
    try
    {
      const auto markers = RoofModelSettings::builderMarkers( type );
      if ( type == RoofType::Hipped )
        BuildingRoof::buildHippedRoofPrismMesh( component, 1.0, markers, samples, &prediction );
      else
        BuildingRoof::buildGabledRoofPrismMesh( component, 1.0, markers, samples, &prediction );
    }
    catch ( const QgsNotSupportedException & )
    {
      prediction = {};
    }
  }

  const QgsRectangle bounds = component.boundingBox();
  // Keep each control point near the user's sketch, even if the automatic fit finds another ridge.
  const double movementLimit = 0.15 * std::min( bounds.width(), bounds.height() );
  QgsPolylineXY proposal = std::move( prediction.ridge );
  auto automaticWidths = prediction.gableWidths;
  if ( type == RoofType::Gabled && proposal.size() == 2 )
    proposal = clipRidgeAxis( component, proposal );
  if ( proposal.size() == ridge.size() )
  {
    auto reversed = proposal;
    std::reverse( reversed.begin(), reversed.end() );
    if ( ridgeDisplacement( reversed, ridge ) < ridgeDisplacement( proposal, ridge ) )
    {
      proposal = std::move( reversed );
      std::swap( automaticWidths[0], automaticWidths[1] );
    }
  }
  const bool nearby = proposal.size() == ridge.size() && ridgeDisplacement( proposal, ridge ) <= movementLimit;
  if ( nearby && prediction.samples.size() >= 12 )
    samples = std::move( prediction.samples );

  double seedEave = eave, seedRise = lift;
  if ( nearby && std::isfinite( prediction.eaveHeight ) && std::isfinite( prediction.ridgeHeight )
       && prediction.ridgeHeight > prediction.eaveHeight )
  {
    seedEave = prediction.eaveHeight;
    seedRise = prediction.ridgeHeight - prediction.eaveHeight;
  }
  if ( type == RoofType::Gabled )
  {
    if ( nearby && validGableWidths( automaticWidths, geometryTolerance( component ) ) )
    {
      RoofPatch patch{ component, {}, 0.0, {}, {}, {} };
      double fittedEave = seedEave, fittedLift = seedRise;
      // Use the runs of the automatic least-squares planes and one shared ridge/eave datum.
      // Reusing the automatic direction also keeps the plane intersection continuous after clipping.
      if ( makeRidgePreview( patch, component, proposal, type, automaticWidths )
           && fitGableHeights( component, proposal, samples, fittedEave, fittedLift, nullptr, automaticWidths ) )
      {
        ridge = std::move( proposal );
        eave = fittedEave;
        lift = fittedLift;
        widths = automaticWidths;
        return true;
      }
    }
    QgsPolylineXY fitted = ridge;
    RoofPatch patch{ component, {}, 0.0, {}, {}, {} };
    if ( !refineGable( component, samples, fitted, seedEave, seedRise, movementLimit )
         || !makeRidgePreview( patch, component, fitted, type ) )
      return false;
    ridge = std::move( fitted );
    eave = seedEave;
    lift = seedRise;
    widths = {};
    return true;
  }

  double bestScore = std::numeric_limits<double>::max();
  QgsPolylineXY bestRidge;
  const auto evaluate = [&]( const QgsPolylineXY &candidate ) {
    RoofPatch patch{ component, {}, 0.0, {}, {}, {} };
    double fittedEave = seedEave, fittedRise = seedRise, score = 0.0;
    if ( !makeRidgePreview( patch, component, candidate, type ) || !fitFacetHeights( patch, samples, fittedEave, fittedRise, &score )
         || score >= bestScore )
      return;
    bestScore = score;
    bestRidge = candidate;
    eave = fittedEave;
    lift = fittedRise;
  };
  evaluate( ridge );
  if ( nearby )
    evaluate( proposal );
  if ( bestRidge.isEmpty() )
    return false;
  ridge = std::move( bestRidge );
  return true;
}

void RoofInteraction::previewRidge( QgsPolylineXY ridge, const QgsGeometry &component, RoofType type,
                                    double eave, double lift, QVector<BuildingRoof::RoofSample> samples,
                                    GableSideWidths widths )
{
  mRidgeVertices = std::move( ridge );
  mRidgeComponent = component;
  mRidgeType = type;
  mRidgeSamples = std::move( samples );
  mGableWidths = widths;
  mAdjustingRidge = true;
  setRidgeHeights( eave, lift );
  applyRidge();
  message( QObject::tr( "拖动屋脊、端点或折点调整位置，滚轮调抬升。Delete 删除屋脊，左键可切换。" ) );
}

void RoofInteraction::setRidgeHeights( double eave, double lift )
{
  const QSignalBlocker eaveBlocker( mUi.eavesElevationSpinBox );
  const QSignalBlocker liftBlocker( mUi.roofLiftHeightSpinBox );
  mUi.eavesElevationSpinBox->setValue( eave );
  mUi.roofLiftHeightSpinBox->setValue( std::max( 0.01, lift ) );
}

QVariantMap RoofInteraction::ridgeRegionValue( const QgsPolylineXY &ridge, const GableSideWidths &widths ) const
{
  QVariantMap region = withRidge( mRegions[mRidgeRegion].toMap(), ridge, mUi.roofLiftHeightSpinBox->value() );
  if ( region.value( QStringLiteral( "whole_support" ) ).toBool() )
    region.insert( QStringLiteral( "ridge_support" ), geometryValue( mFootprint ) );
  region.insert( QStringLiteral( "height" ), mUi.eavesElevationSpinBox->value() );
  region.insert( QStringLiteral( "ridge_type" ), RoofModelSettings::typeId( mRidgeType ) );
  if ( mRidgeType == RoofType::Gabled )
  {
    region.insert( QStringLiteral( "fitted_gable" ), true );
    if ( validGableWidths( widths, geometryTolerance( mRidgeComponent ) ) )
      region.insert( QStringLiteral( "gable_widths" ), QVariantList{ widths[0], widths[1] } );
  }
  return region;
}

void RoofInteraction::applyRidge()
{
  const bool updated = setRegion( mRidgeRegion, ridgeRegionValue( mRidgeVertices, mGableWidths ) );
  updateStoredRidges();
  updateRidgeOutline();
  updateDeleteRidgeButton();
  if ( updated )
    mChanged();
}

void RoofInteraction::startRidgeDrag( QgsMapMouseEvent *event )
{
  if ( mRegions[mRidgeRegion].toMap().contains( QStringLiteral( "ridge_support" ) ) )
    return;
  const auto &settings = mCanvas->mapSettings();
  const QgsPointXY point = event->originalMapPoint();
  const double tolerance = 8.0 * settings.mapUnitsPerPixel();
  mDraggedRidgeVertex = -1;
  QgsPolylineXY vertices;
  double closest = tolerance;
  bool overSegment = false;
  for ( int index = 0; index < mRidgeVertices.size(); ++index )
  {
    const QgsPointXY vertex = settings.layerToMapCoordinates( mLayer, mRidgeVertices[index] );
    const double distance = vertex.distance( point );
    if ( distance <= closest )
    {
      closest = distance;
      mDraggedRidgeVertex = index;
    }
    if ( !vertices.isEmpty() && vertices.last() != vertex )
      overSegment |= interpolate( vertices.last(), vertex, segmentParameter( vertices.last(), vertex, point ) ).distance( point ) <= tolerance;
    vertices.append( vertex );
  }
  if ( mDraggedRidgeVertex >= 0 || overSegment )
    mRidgeDragStart = settings.mapToLayerCoordinates( mLayer, point );
}

QgsPolylineXY RoofInteraction::draggedRidge( QgsMapMouseEvent *event ) const
{
  const QgsPointXY target = mCanvas->mapSettings().mapToLayerCoordinates( mLayer, event->originalMapPoint() );
  const double dx = target.x() - mRidgeDragStart->x(), dy = target.y() - mRidgeDragStart->y();
  QgsPolylineXY ridge = mRidgeVertices;
  for ( int index = 0; index < ridge.size(); ++index )
  {
    if ( mDraggedRidgeVertex < 0 || mDraggedRidgeVertex == index )
      ridge[index] = QgsPointXY( ridge[index].x() + dx, ridge[index].y() + dy );
  }
  if ( mRidgeType == RoofType::Gabled )
  {
    ridge = clipRidgeAxis( mRidgeComponent, ridge );
    if ( !ridge.isEmpty() && !validGableWidths( mGableWidths ) )
      ridge = alignRidgeToEaves( mRidgeComponent, ridge );
    return ridge;
  }
  if ( mRidgeType == RoofType::BrokenGabled )
  {
    const QgsGeometry boundary = boundaryOf( mRidgeComponent );
    for ( int index : { 0, static_cast<int>( ridge.size() ) - 1 } )
    {
      if ( mDraggedRidgeVertex >= 0 && mDraggedRidgeVertex != index )
        continue;
      QgsPointXY closest;
      int next = -1;
      if ( boundary.closestSegmentWithContext( ridge[index], closest, next, nullptr, 0.0 ) >= 0.0 )
        ridge[index] = closest;
    }
  }
  return ridge;
}

bool RoofInteraction::release( QgsMapMouseEvent *event )
{
  if ( mVertexPress && event->button() == Qt::LeftButton )
  {
    const bool dragged = ( event->originalPixelPoint() - *mVertexPress ).manhattanLength() >= QApplication::startDragDistance();
    mVertexPress.reset();
    const bool wasPreviewing = mVertexPreview.has_value();
    mVertexPreview.reset();
    if ( dragged && mMovingVertex )
    {
      const QgsPointXY to = regionDragTarget( event, *mMovingVertex );
      QString failure;
      const bool changed = modifyRegionVertex( VertexEdit::Move, *mMovingVertex, to, nullptr, &failure );
      mMovingVertex.reset();
      if ( changed )
        mChanged();
      else if ( !failure.isEmpty() )
        message( failure, Qgis::MessageLevel::Warning );
    }
    updateOutline();
    if ( wasPreviewing )
      notifyPreviewChanged();
    return true;
  }
  if ( !mRidgeDragStart || event->button() != Qt::LeftButton )
    return false;
  const bool moved = mCanvas->mapSettings().mapToLayerCoordinates( mLayer, event->originalMapPoint() ).distance( *mRidgeDragStart )
                     > geometryTolerance( mRidgeComponent );
  QgsPolylineXY ridge = moved ? draggedRidge( event ) : QgsPolylineXY();
  const bool wasPreviewing = !mRidgeDragPreview.isEmpty();
  mRidgeDragPreview.clear();
  mRidgeDragStart.reset();
  if ( moved )
  {
    double eave = mUi.eavesElevationSpinBox->value(), lift = mUi.roofLiftHeightSpinBox->value();
    const auto widths = mRidgeType == RoofType::Gabled && !ridge.isEmpty()
                        ? movedGableWidths( mRidgeVertices, ridge, mGableWidths ) : GableSideWidths{};
    RoofPatch patch{ mRidgeComponent, {}, 0.0, {}, {}, {} };
    if ( makeRidgePreview( patch, mRidgeComponent, ridge, mRidgeType, widths ) )
    {
      if ( mRidgeType == RoofType::Gabled )
        fitGableHeights( mRidgeComponent, ridge, mRidgeSamples, eave, lift, nullptr, widths );
      else
        fitFacetHeights( patch, mRidgeSamples, eave, lift );
      mRidgeVertices = ridge;
      mGableWidths = widths;
      setRidgeHeights( eave, lift );
      applyRidge();
    }
    else
      message( QObject::tr( "这个位置无法成坡，已保留原屋脊。四面坡端点应留在区域内，折线双坡的折点应留在区域内。" ), Qgis::MessageLevel::Warning );
  }
  updateRidgeOutline();
  if ( wasPreviewing )
    notifyPreviewChanged();
  return true;
}

bool RoofInteraction::startRidgeAdjustment()
{
  if ( mRidgeVertices.size() < 2 )
  {
    message( QObject::tr( "请至少绘制两个屋脊点。" ), Qgis::MessageLevel::Warning );
    return false;
  }
  const QgsGeometry region = regionGeometry( mRegions[mRidgeRegion].toMap() );
  const QgsGeometry component = ridgeComponent( region, mRidgeVertices );
  const RoofType type = component.isEmpty() ? RoofType::None : ridgeTypeForGeometry( component, mRidgeVertices );
  RoofPatch candidate{ component, {}, 0.0, {}, {}, {} };
  if ( component.isEmpty() || !makeRidgePreview( candidate, component, mRidgeVertices, type ) )
  {
    message( QObject::tr( "直双坡画两个贴边点，折线双坡画两个贴边端点和一个内部折点，四面坡画两个内部端点。" ), Qgis::MessageLevel::Warning );
    return false;
  }

  QgsPolylineXY ridge = mRidgeVertices;
  double eave = mUi.eavesElevationSpinBox->value(), lift = mUi.roofLiftHeightSpinBox->value();
  QVector<BuildingRoof::RoofSample> samples;
  GableSideWidths widths{};
  const bool fitted = fitDrawnRidge( component, type, ridge, eave, lift, samples, widths );
  previewRidge( std::move( ridge ), component, type, eave, lift, std::move( samples ), widths );
  if ( !fitted && !mUi.pointCloudComboBox->currentData().toString().isEmpty() )
    message( QObject::tr( "当前点云未能可靠拟合，已按手绘屋脊建模，可拖动或用滚轮微调。" ) );
  return true;
}

void RoofInteraction::updateRidgeOutline( const QgsPointXY *cursor, const QgsPolylineXY &preview )
{
  if ( !mCanvas || !mLayer || mRidgeRegion < 0 )
    return;
  if ( !mOutline )
  {
    mOutline = std::make_unique<QgsRubberBand>( mCanvas, Qgis::GeometryType::Polygon );
    mOutline->setStrokeColor( QColor( 0, 139, 190 ) );
    mOutline->setFillColor( QColor( 0, 139, 190, 35 ) );
    mOutline->setWidth( 2 );
    const QgsGeometry region = regionGeometry( mRegions[mRidgeRegion].toMap() );
    mOutline->setToGeometry( region, mLayer );
  }
  if ( !mRidgeOutline )
  {
    mRidgeOutline = std::make_unique<QgsRubberBand>( mCanvas, Qgis::GeometryType::Line );
    mRidgeOutline->setStrokeColor( QColor( 215, 96, 20 ) );
    mRidgeOutline->setWidth( 3 );
    mRidgeOutline->setIcon( QgsRubberBand::ICON_CIRCLE );
  }
  mRidgeOutline->reset( Qgis::GeometryType::Line );
  if ( mAdjustingRidge && mRegions[mRidgeRegion].toMap().contains( QStringLiteral( "ridge_support" ) ) )
  {
    const QgsGeometry ridge = visibleRidge( mRidgeRegion );
    if ( ridge.type() == Qgis::GeometryType::Line )
      mRidgeOutline->setToGeometry( ridge, mLayer );
    return;
  }
  const QgsPolylineXY &vertices = preview.isEmpty() ? mRidgeVertices : preview;
  for ( int i = 0; i < vertices.size(); ++i )
    mRidgeOutline->addPoint( mCanvas->mapSettings().layerToMapCoordinates( mLayer, vertices[i] ), !cursor && i == vertices.size() - 1 );
  if ( cursor )
    mRidgeOutline->addPoint( mCanvas->mapSettings().layerToMapCoordinates( mLayer, *cursor ) );

  if ( mAdjustingRidge )
  {
    if ( !mVertexHandles )
    {
      mVertexHandles = std::make_unique<QgsRubberBand>( mCanvas, Qgis::GeometryType::Point );
      mVertexHandles->setIcon( QgsRubberBand::ICON_CIRCLE );
      mVertexHandles->setIconSize( 8 );
      mVertexHandles->setStrokeColor( QColor( 215, 96, 20 ) );
      mVertexHandles->setFillColor( Qt::white );
    }
    mVertexHandles->setToGeometry( QgsGeometry::fromMultiPointXY( vertices ), mLayer );
  }
}

void RoofInteraction::move( QgsMapMouseEvent *event )
{
  if ( ( mVertexPress || mRidgeDragStart ) && !event->buttons().testFlag( Qt::LeftButton ) )
    cancelDrag();
  if ( mVertexPress && mMovingVertex && event->buttons().testFlag( Qt::LeftButton )
       && ( mVertexPreview || ( event->originalPixelPoint() - *mVertexPress ).manhattanLength() >= QApplication::startDragDistance() ) )
  {
    mVertexPreview = regionDragTarget( event, *mMovingVertex );
    updateOutline();
    notifyPreviewChanged();
    return;
  }
  if ( mRidgeDragStart )
  {
    mRidgeDragPreview = draggedRidge( event );
    updateRidgeOutline( nullptr, mRidgeDragPreview );
    notifyPreviewChanged();
    return;
  }
  if ( !mRidgeVertices.isEmpty() && !mAdjustingRidge && mCanvas && mLayer )
  {
    const QgsPointXY cursor = ridgePoint( event );
    updateRidgeOutline( &cursor );
  }
  if ( mUi.drawRegionCheckBox->isChecked() && mAdjustingRegion.isEmpty() && mCanvas && mLayer )
  {
    const RegionPoint cursor = regionPoint( event );
    highlightBoundary( cursor.boundaryVertex );
    if ( !mVertices.isEmpty() )
    {
      if ( event->modifiers().testFlag( Qt::ShiftModifier ) )
      {
        const auto trace = traceSelectedSegment( cursor );
        if ( trace.isEmpty() )
          updateOutline();
        else
          updateOutline( &trace.last().point, trace );
      }
      else
        updateOutline( &cursor.point, event->modifiers().testFlag( Qt::AltModifier ) ? traceBoundary( mVertices.last(), cursor ) : QVector<RegionPoint>() );
    }
  }
}

bool RoofInteraction::wheel( QWheelEvent *event )
{
  if ( event->angleDelta().y() == 0 )
    return false;
  QDoubleSpinBox *elevation = nullptr;
  if ( mAdjustingRidge )
    elevation = mUi.roofLiftHeightSpinBox;
  else if ( hasSelectedRegion() )
    elevation = mUi.eavesElevationSpinBox;
  if ( !elevation )
    return false;
  elevation->setValue( elevation->value() + elevation->singleStep() * event->angleDelta().y() / 120.0 );
  return true;
}

void RoofInteraction::removeLastSketchPoint()
{
  if ( !mVertices.isEmpty() )
  {
    mVertices.removeLast();
    while ( !mVertices.isEmpty() && mVertices.last().intermediate )
      mVertices.removeLast();
    highlightBoundary( mVertices.isEmpty() ? -1 : mVertices.last().boundaryVertex );
    updateOutline();
  }
  else if ( !mAdjustingRidge && !mRidgeVertices.isEmpty() )
  {
    mRidgeVertices.removeLast();
    if ( mRidgeVertices.isEmpty() )
      cancelRidge();
    else
      updateRidgeOutline();
  }
}

bool RoofInteraction::keyPress( QKeyEvent *event )
{
  if ( !hasBuilding() )
    return false;
  if ( event->matches( QKeySequence::Undo ) )
  {
    undo();
    return true;
  }

  const int key = event->key();
  // QGIS otherwise uses these keys to delete selected vector features.
  const bool deleteKey = key == Qt::Key_Delete || key == Qt::Key_Backspace;
  if ( deleteKey && ( mVertexPress || mRidgeDragStart || ( key == Qt::Key_Delete && event->isAutoRepeat() ) ) )
    return true;
  if ( key == Qt::Key_Backspace )
  {
    removeLastSketchPoint();
    return true;
  }
  const bool finish = key == Qt::Key_Return || key == Qt::Key_Enter;
  if ( mUi.drawRidgeCheckBox->isChecked() )
  {
    if ( finish && !mAdjustingRidge && !mRidgeVertices.isEmpty() )
    {
      startRidgeAdjustment();
      return true;
    }
    if ( key == Qt::Key_Delete && mAdjustingRidge )
    {
      deleteSelectedRoofShape();
      return true;
    }
    if ( key == Qt::Key_Escape )
    {
      if ( mRidgeVertices.isEmpty() )
        mUi.drawRidgeCheckBox->setChecked( false );
      else
        cancelRidge();
      return true;
    }
    return deleteKey;
  }
  if ( !mUi.drawRegionCheckBox->isChecked() )
    return deleteKey;
  if ( finish && !mVertices.isEmpty() )
  {
    finishRegionSketch( !event->modifiers().testFlag( Qt::ControlModifier ) );
    return true;
  }
  if ( key == Qt::Key_Delete && mAdjustingRegionIndex >= 0 )
  {
    QVariantList regions = mRegions;
    const QVariantMap removed = regions[mAdjustingRegionIndex].toMap();
    regions.removeAt( mAdjustingRegionIndex );
    if ( !setRegions( std::move( regions ) ) )
      return true;
    const QString dismissed = removed.value( QStringLiteral( "detected_source" ), removed.value( QStringLiteral( "wkb" ) ) ).toString();
    if ( !dismissed.isEmpty() )
      mDismissedDetectedRegions.insert( dismissed );
    if ( dismissed.startsWith( QStringLiteral( "auto:inner:" ) ) )
    {
      // An edited inner ring can produce a candidate with a new source key.
      mDismissedDetectedRegions.insert( removed.value( QStringLiteral( "wkb" ) ).toString() );
    }
    cancelDraft();
    updateRegionBoundaries();
    updateStoredRidges();
    mChanged();
    message( QObject::tr( "已删除所选区域。Ctrl+Z 可撤销。" ) );
    return true;
  }
  if ( key == Qt::Key_Escape )
  {
    if ( event->isAutoRepeat() )
      return true;
    if ( hasSelectedRegion() )
      deselectRegion();
    else if ( !mVertices.isEmpty() )
      cancelDraft();
    else
      mUi.drawRegionCheckBox->setChecked( false );
    return true;
  }
  return deleteKey;
}

void RoofInteraction::updateOutline( const QgsPointXY *cursor, const QVector<RegionPoint> &trace )
{
  mVertexHandles.reset();
  const QVariantMap selected = hasSelectedRegion() ? mRegions[mAdjustingRegionIndex].toMap() : QVariantMap();
  const bool opening = isRoofOpening( selected );
  mUi.eavesElevationLabel->setText( opening ? QObject::tr( "开口平台高程" ) : QObject::tr( "檐口高程" ) );
  mUi.eavesElevationSpinBox->setToolTip( opening ? QObject::tr( "开口内水平平台的实际高程。开口边缘按平台和周围屋面的高差接竖面。" ) : QString() );
  const QSignalBlocker openingBlocker( mUi.roofOpeningCheckBox );
  mUi.roofOpeningCheckBox->setChecked( opening );
  mUi.roofOpeningCheckBox->setEnabled( opening || ( hasSelectedRegion() && !isRemainder( selected )
                                       && !isWholeRegion( mFootprint, selected ) ) );
  mUi.roofLiftHeightSpinBox->setEnabled( !opening );
  const auto pair = hasSelectedRegion() ? findFrustumRegions( mFootprint, mRegions, frustumMode() ) : FrustumRegions();
  const bool activeUpper = hasSelectedRegion() && mAdjustingRegionIndex == pair.upper;
  const int connectionUpper = slopeConnectionUpper( pair.upper, pair.lower );
  const bool canConnect = connectionUpper >= 0;
  const QSignalBlocker connectionBlocker( mUi.slopeConnectionCheckBox );
  mUi.slopeConnectionCheckBox->setChecked( canConnect && connectionUpper == pair.upper );
  mUi.slopeConnectionCheckBox->setEnabled( canConnect );
  if ( canConnect )
    mUi.slopeConnectionCheckBox->setToolTip( QObject::tr( "将上表面用坡面连接到整栋建筑外轮廓。" ) );
  else
    mUi.slopeConnectionCheckBox->setToolTip( QObject::tr( "请选中建筑轮廓内的一个平面作为上表面。" ) );
  if ( !mUi.drawRegionCheckBox->isChecked() || !mCanvas || !mLayer )
  {
    mOutline.reset();
    return;
  }
  if ( !mOutline )
  {
    mOutline = std::make_unique<QgsRubberBand>( mCanvas, Qgis::GeometryType::Line );
    mOutline->setWidth( 2 );
    mOutline->setIcon( QgsRubberBand::ICON_CIRCLE );
  }
  mOutline->setStrokeColor( opening ? QColor( 196, 58, 47 ) : QColor( 0, 139, 190 ) );
  mOutline->setFillColor( opening ? QColor( 196, 58, 47, 45 ) : QColor( 0, 139, 190, 35 ) );
  if ( !mVertices.isEmpty() )
  {
    mOutline->reset( Qgis::GeometryType::Line );
    for ( const RegionPoint &vertex : std::as_const( mVertices ) )
      mOutline->addPoint( mCanvas->mapSettings().layerToMapCoordinates( mLayer, vertex.point ), false );
    for ( const RegionPoint &vertex : trace )
      mOutline->addPoint( mCanvas->mapSettings().layerToMapCoordinates( mLayer, vertex.point ), false );
    mOutline->addPoint( mCanvas->mapSettings().layerToMapCoordinates( mLayer, cursor ? *cursor : mVertices.last().point ) );
    return;
  }
  QgsGeometry outline = mAdjustingRegion;
  if ( hasSelectedRegion() )
  {
    if ( activeUpper )
      mUi.eavesElevationLabel->setText( QObject::tr( "上表面高程" ) );
    else if ( pair.upper >= 0 && mAdjustingRegionIndex == pair.lower )
    {
      mUi.eavesElevationLabel->setText( QObject::tr( "下表面高程" ) );
      outline = polygonalPart( outline.difference( pair.top ) );
    }
  }
  if ( outline.isEmpty() )
    mOutline->reset( Qgis::GeometryType::Polygon );
  else
    mOutline->setToGeometry( outline, mLayer );
  if ( canMoveRegionVertices() )
  {
    const QgsGeometry shape = activeRegionShape();
    QgsMultiPointXY points;
    auto vertices = shape.vertices();
    while ( vertices.hasNext() )
      points.append( QgsPointXY( vertices.next() ) );
    mVertexHandles = std::make_unique<QgsRubberBand>( mCanvas, Qgis::GeometryType::Point );
    mVertexHandles->setIcon( QgsRubberBand::ICON_CIRCLE );
    mVertexHandles->setIconSize( mMovingVertex ? 10 : 7 );
    mVertexHandles->setStrokeColor( QColor( 0, 105, 150 ) );
    mVertexHandles->setFillColor( QColor( 255, 255, 255 ) );
    if ( mMovingVertex )
      points = { mVertexPreview.value_or( *mMovingVertex ) };
    mVertexHandles->setToGeometry( QgsGeometry::fromMultiPointXY( points ), mLayer );
  }
}

void RoofInteraction::message( const QString &text, Qgis::MessageLevel level ) const
{
  if ( mIface )
    mIface->messageBar()->pushMessage( QObject::tr( "屋顶编辑" ), text, level, 5 );
}

BuildingRoof::MeshResult RoofInteraction::buildFootprintPreview( const QgsGeometry &geometry, double height )
{
  RoofModelSettings::Selection outline;
  outline.regionBaseHeight = std::isfinite( height ) && height > 0.0 ? height : 3.0;
  outline.regions.append( regionValue( geometry, outline.regionBaseHeight ) );
  return build( geometry, outline );
}

BuildingRoof::MeshResult RoofInteraction::build( const QgsGeometry &geometry, const RoofModelSettings::Selection &selection )
{
  BuildingRoof::MeshResult result;
  result.error = QObject::tr( "无法根据绘制区域生成屋顶网格，请检查建筑轮廓和区域范围。" );
  const QgsGeometry footprint = polygonalPart( geometry );
  if ( footprint.isEmpty() || !footprint.isGeosValid() || !std::isfinite( selection.regionBaseHeight ) )
    return result;
  QVector<RoofPatch> patches;
  QVector<QgsGeometry> coverage;
  QVector<RoofOpening> openings;
  QVector<QgsGeometry> openingShapes;
  for ( const QVariant &value : selection.regions )
  {
    const QVariantMap region = value.toMap();
    if ( !isRoofOpening( region ) )
      continue;
    const QgsGeometry openingOutline = regionGeometry( region );
    const double height = region.value( QStringLiteral( "height" ) ).toDouble();
    if ( openingOutline.isEmpty() || !openingOutline.isGeosValid() || !std::isfinite( height ) )
      return result;
    const QgsGeometry clipped = footprint.intersection( openingOutline );
    if ( clipped.isNull() )
      return result;
    const QgsGeometry opening = polygonalPart( clipped );
    if ( !opening.isEmpty() )
    {
      openings.append( { opening, height } );
      openingShapes.append( opening );
    }
  }
  const QgsGeometry openingArea = QgsGeometry::unaryUnion( openingShapes );
  if ( !openings.isEmpty() && openingArea.isEmpty() )
    return result;
  const auto addPatch = [&]( RoofPatch patch ) {
    if ( !cutRoofOpenings( patch, openingArea ) )
      return false;
    if ( !patch.geometry.isEmpty() )
    {
      coverage.append( patch.geometry );
      patches.append( std::move( patch ) );
    }
    return true;
  };
  FrustumRegions connected;
  const FrustumRegions pair = findFrustumRegions( footprint, selection.regions, selection.type == RoofType::Frustum );
  if ( pair.upper >= 0 )
  {
    const double lower = frustumBaseHeight( pair, selection.regions, selection.regionBaseHeight );
    const double upper = selection.regions[pair.upper].toMap().value( QStringLiteral( "height" ) ).toDouble();
    const QgsGeometry area = polygonalPart( footprint.intersection( pair.outline ) );
    if ( !area.isEmpty() && std::isfinite( lower ) && std::isfinite( upper ) && upper > lower )
    {
      RoofPatch roof{ area, boundaryOf( area ), lower, {}, {}, {} };
      if ( addFrustumFacets( roof, pair.outline, pair.top, upper - lower ) )
      {
        if ( !addPatch( std::move( roof ) ) )
          return result;
        connected = pair;
      }
    }
  }
  QVector<QgsGeometry> verticalCuts( selection.regions.size() );
  for ( int index = 0; index < selection.regions.size(); ++index )
  {
    const auto region = selection.regions[index].toMap();
    const auto choice = region.value( QStringLiteral( "slope_connection" ) );
    if ( isRoofOpening( region ) || !choice.isValid() || choice.toBool() )
      continue;
    const auto vertical = findFrustumRegions( footprint, selection.regions, false, index );
    if ( vertical.lower < 0 )
      continue;
    QgsGeometry &cut = verticalCuts[vertical.lower];
    cut = cut.isEmpty() ? vertical.top : cut.combine( vertical.top );
  }
  const bool connectedBySlope = connected.upper >= 0
                                && selection.regions[connected.upper].toMap().value( QStringLiteral( "slope_connection" ) ).toBool();
  for ( int index = 0; index < selection.regions.size(); ++index )
  {
    if ( index == connected.upper || index == connected.lower )
      continue;
    const QVariantMap region = selection.regions[index].toMap();
    if ( isRoofOpening( region ) )
      continue;
    if ( connectedBySlope && isFrustumPlane( region )
         && ( isWholeRegion( footprint, region ) || region.value( QStringLiteral( "whole_support" ) ).toBool() ) )
      continue;
    QgsGeometry outline = regionGeometry( region );
    const double height = region.value( QStringLiteral( "height" ) ).toDouble();
    // Planes enclosing the chosen top are intermediate levels of the same roof.
    if ( connectedBySlope && !isAutomaticRegion( region ) && isFrustumPlane( region ) && !outline.isEmpty()
         && connected.outline.contains( outline ) && outline.contains( connected.top )
         && ( outline.area() - connected.top.area() > areaTolerance( outline ) || outline.isGeosEqual( connected.top ) ) )
      continue;
    if ( connected.upper >= 0 && isRemainder( region ) && !outline.isEmpty() )
      outline = polygonalPart( outline.difference( connected.outline ) );
    if ( outline.isEmpty() && isRemainder( region ) )
      continue;
    if ( outline.isEmpty() || !outline.isGeosValid() || !std::isfinite( height ) )
      return result;
    QgsGeometry intersection = footprint.equals( outline ) ? footprint : footprint.intersection( outline );
    if ( !verticalCuts[index].isEmpty() && !intersection.isNull() )
      intersection = intersection.difference( verticalCuts[index] );
    if ( intersection.isNull() )
      return result;
    const QgsGeometry patch = polygonalPart( intersection );
    if ( patch.isEmpty() )
      continue;
    RoofPatch roofPatch{ patch, boundaryOf( patch ), height, {}, {}, {} };
    const QgsGeometry ridge = storedGeometry( region, QStringLiteral( "ridge" ) );
    if ( region.contains( QStringLiteral( "frustum_top" ) ) )
    {
      const QgsGeometry support = storedGeometry( region, QStringLiteral( "frustum_support" ) );
      const QgsGeometry top = storedGeometry( region, QStringLiteral( "frustum_top" ) );
      if ( !addFrustumFacets( roofPatch, support.isEmpty() ? outline : support, top, region.value( QStringLiteral( "frustum_lift" ) ).toDouble() ) )
      {
        result.error = QObject::tr( "无法生成棱台屋顶，请检查平顶是否完全位于外轮廓内部，以及抬升高度是否大于零。" );
        return result;
      }
    }
    else if ( !ridge.isEmpty() )
    {
      try
      {
        const QgsGeometry support = storedGeometry( region, QStringLiteral( "ridge_support" ) );
        const auto vertices = ridge.asPolyline();
        QgsGeometry ridgeOutline = support.isEmpty() ? outline : support;
        if ( ridgeOutline.isMultipart() )
          ridgeOutline = ridgeComponent( ridgeOutline, vertices );
        if ( ridgeOutline.isEmpty() || !addRidgeFacets( roofPatch, ridgeOutline, vertices, region.value( QStringLiteral( "ridge_lift" ) ).toDouble(),
                              storedRidgeType( region ), storedGableWidths( region ) ) )
        {
          result.error = QObject::tr( "无法根据保存的屋脊线生成坡面，请检查屋脊线位置。" );
          return result;
        }
      }
      catch ( const QgsNotSupportedException & )
      {
        result.error = QObject::tr( "当前 GEOS 版本不支持屋脊建模所需的约束三角剖分。" );
        return result;
      }
    }
    if ( !addPatch( std::move( roofPatch ) ) )
      return result;
  }
  if ( patches.isEmpty() && openings.isEmpty() )
    return result;
  // A shared portion of two openings is set to the lower platform elevation.
  std::stable_sort( openings.begin(), openings.end(), []( const RoofOpening &a, const RoofOpening &b ) {
    return a.platformHeight < b.platformHeight;
  } );
  QgsGeometry platformCoverage;
  for ( const RoofOpening &opening : openings )
  {
    const QgsGeometry remaining = platformCoverage.isEmpty() ? opening.geometry : opening.geometry.difference( platformCoverage );
    if ( remaining.isNull() )
      return result;
    const QgsGeometry platform = polygonalPart( remaining );
    if ( platform.isEmpty() )
      continue;
    patches.append( { platform, boundaryOf( platform ), opening.platformHeight, {}, {}, {} } );
    platformCoverage = platformCoverage.isEmpty() ? platform : platformCoverage.combine( platform );
    if ( platformCoverage.isEmpty() )
      return result;
  }
  if ( !openingArea.isEmpty() )
    coverage.append( openingArea );
  const QgsGeometry covered = coverage.size() == 1 ? coverage.first() : QgsGeometry::unaryUnion( coverage );
  if ( covered.isNull() )
    return result;
  const QgsGeometry difference = footprint.difference( covered );
  if ( difference.isNull() )
    return result;
  // The original building remains under the unedited part of the footprint.
  // Do not grow edited roof patches into that part, even across a small gap.
  const QgsGeometry originalTop = polygonalPart( difference );
  if ( !originalTop.isEmpty() )
    patches.append( { originalTop, boundaryOf( originalTop ), selection.regionBaseHeight, {}, {}, {} } );
  const auto faces = roofFaces( patches, footprint.boundingBox().center() );

  double floor = 0.0;
  for ( const RoofPatch &patch : std::as_const( patches ) )
  {
    floor = std::min( floor, patch.height );
    for ( const RoofFacet &facet : patch.facets )
    {
      auto vertices = facet.geometry.vertices();
      while ( vertices.hasNext() )
        floor = std::min( floor, facet.heightAt( QgsPointXY( vertices.next() ) ) );
    }
  }
  if ( floor < 0.0 )
    floor -= 0.1;
  try
  {
    QVector<RoofPatch> visiblePatches;
    const double grid = 2.0 * geometryTolerance( footprint );
    if ( !faces || !buildRoofEnvelope( result.mesh, *faces, footprint, floor, grid, visiblePatches ) )
    {
      result.mesh = {};
      visiblePatches.clear();
      if ( !faces || !buildRoofEnvelope( result.mesh, *faces, footprint, floor, 4.0 * grid, visiblePatches ) )
      {
        result.error = QObject::tr( "无法闭合相交屋面的网格，请检查绘制区域边界。" );
        return result;
      }
    }
    for ( const RoofPatch &patch : std::as_const( patches ) )
    {
      result.mesh.structureLines += patch.slopeLines;
      if ( patch.slopeLines.isEmpty() )
        appendPlaneCreases( result.mesh, patch );
    }
    appendFootprintLines( result.mesh, footprint, visiblePatches, floor );
  }
  catch ( const QgsNotSupportedException & )
  {
    result.error = QObject::tr( "当前 GEOS 版本不支持屋顶区域所需的约束三角剖分。" );
    return result;
  }
  result.success = true;
  result.error.clear();
  return result;
}
