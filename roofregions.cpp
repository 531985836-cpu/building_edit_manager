#include "roofregions.h"

#include <qgsgeos.h>
#include <qgslinestring.h>
#include <qgspolygon.h>
#include <QHash>
#include <QSet>
#include <QTransform>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <optional>
#include <tuple>
#include <unordered_map>
#include <utility>

namespace
{
  using Plane = BuildingRoof::SpatialRoofPlane;
  using Cell = std::array<qint64, 3>;
  constexpr double MinimumUpwardNormal = 0.259; // Cosine of the maximum roof slope, 75 degrees.
  constexpr double MinimumHorizontalNormal = 0.989; // Match the horizontal RANSAC slope limit.
  constexpr int diagnosticPreviewLimit = 40000;
  constexpr int minimumRoofPatchPoints = 9;

  int diagnosticStride( qsizetype count )
  {
    return std::max<qsizetype>( 1, ( count + diagnosticPreviewLimit - 1 ) / diagnosticPreviewLimit );
  }

  void capturePoint( RoofRegions::DiagnosticPoints &snapshot, const QgsPoint &point, int stride )
  {
    if ( snapshot.count++ % stride == 0 )
      snapshot.preview.append( QgsPointXY( point.x(), point.y() ) );
  }

  struct CellHash
  {
    size_t operator()( const Cell &cell ) const
    {
      size_t result = 0;
      for ( qint64 coordinate : cell )
        result ^= std::hash<qint64>{}( coordinate ) + size_t( 0x9e3779b9 ) + ( result << 6 ) + ( result >> 2 );
      return result;
    }
  };

  struct RoofCloud
  {
    QgsPointXY origin;
    double cellSize;
    QVector<BuildingRoof::RoofSample> samples;
  };

  // Equivalent rings can arrive with a different start or winding from the
  // layer provider. Give every overlay the same vertex order, including the
  // intermediate clipping operations that precede shared seam fitting.
  QgsGeometry orderedDetectionFootprint( const QgsGeometry &source )
  {
    auto footprint = source.forcePolygonClockwise();
    const auto rotateRing = []( QgsCurve *curve ) {
      auto *ring = qgsgeometry_cast<QgsLineString *>( curve );
      if ( !ring || ring->numPoints() < 4 || !ring->isClosed() )
        return;
      // Northernmost vertex, breaking ties to the east.
      int first = 0;
      for ( int i = 1; i < ring->numPoints() - 1; ++i )
        if ( ring->yAt( i ) > ring->yAt( first )
             || ( ring->yAt( i ) == ring->yAt( first ) && ring->xAt( i ) > ring->xAt( first ) ) )
          first = i;
      // scroll() retains the cached signed area computed in the previous
      // summation order. Rebuild the sequence so the sampling grid also
      // uses the canonical area, preserving every coordinate including Z/M.
      QgsPointSequence points;
      ring->points( points );
      std::rotate( points.begin(), points.begin() + first, points.end() - 1 );
      points.last() = points.first();
      ring->setPoints( points );
    };
    auto parts = footprint.parts();
    while ( parts.hasNext() )
    {
      if ( auto *polygon = qgsgeometry_cast<QgsPolygon *>( parts.next() ) )
      {
        rotateRing( polygon->exteriorRing() );
        for ( int i = 0; i < polygon->numInteriorRings(); ++i )
          rotateRing( polygon->interiorRing( i ) );
      }
    }
    return footprint;
  }

  RoofCloud filterFacades( const QgsGeometry &footprint, const QVector<BuildingRoof::RoofSample> &samples,
                          const std::function<bool()> &canceled, RoofRegions::Diagnostics *diagnostics )
  {
    const QgsRectangle bounds = footprint.boundingBox();
    const double cellSize = std::clamp( 1.35 * std::sqrt( footprint.area() / samples.size() ), 0.10, 0.70 );
    RoofCloud cloud{ QgsPointXY( bounds.xMinimum(), bounds.yMinimum() ), cellSize, {} };
    const double originZ = samples.first().point.z();
    const auto gridCoordinate = [cellSize]( double offset ) { return static_cast<qint64>( std::floor( offset / cellSize ) ); };
    struct Accumulator
    {
      double x = 0.0;
      double y = 0.0;
      double z = 0.0;
      int count = 0;
    };
    std::unordered_map<Cell, Accumulator, CellHash> cells;
    for ( int i = 0; i < samples.size(); ++i )
    {
      if ( i % 4096 == 0 && canceled() )
        return cloud;
      const QgsPoint &point = samples[i].point;
      const double x = point.x() - cloud.origin.x();
      const double y = point.y() - cloud.origin.y();
      const double z = point.z() - originZ;
      Accumulator &cell = cells[{ gridCoordinate( x ), gridCoordinate( y ), gridCoordinate( z ) }];
      cell.x += x;
      cell.y += y;
      cell.z += z;
      ++cell.count;
    }
    std::unordered_map<Cell, QgsPoint, CellHash> voxels;
    voxels.reserve( cells.size() );
    QVector<Cell> ordered;
    ordered.reserve( static_cast<int>( cells.size() ) );
    for ( const auto &[key, value] : cells )
    {
      ordered.append( key );
      voxels.emplace( key, QgsPoint( cloud.origin.x() + value.x / value.count, cloud.origin.y() + value.y / value.count,
                                     originZ + value.z / value.count ) );
    }
    cells.clear();
    std::sort( ordered.begin(), ordered.end() );

    constexpr int neighborhoodRadiusCells = 3;
    const double neighborhoodRadius = neighborhoodRadiusCells * cellSize;
    const double reachSquared = neighborhoodRadius * neighborhoodRadius;
    const int stride = diagnosticStride( ordered.size() );
    QVector<QgsPoint> neighborhood;
    const auto neighborhoodAt = [&]( const Cell &key, const QgsPoint &point ) {
      neighborhood.clear();
      for ( int dz = -neighborhoodRadiusCells; dz <= neighborhoodRadiusCells; ++dz )
        for ( int dy = -neighborhoodRadiusCells; dy <= neighborhoodRadiusCells; ++dy )
          for ( int dx = -neighborhoodRadiusCells; dx <= neighborhoodRadiusCells; ++dx )
          {
            const auto found = voxels.find( { key[0] + dx, key[1] + dy, key[2] + dz } );
            if ( found == voxels.end() )
              continue;
            const QgsPoint &other = found->second;
            const double x = other.x() - point.x(), y = other.y() - point.y(), z = other.z() - point.z();
            if ( x * x + y * y + z * z <= reachSquared )
              neighborhood.append( other );
          }
    };
    const auto canFit = [&]( const Plane &plane ) {
      return plane.success && plane.minorSpread >= 0.30 * cellSize && plane.rmse <= 0.40 * plane.minorSpread;
    };
    const auto confirmsFacade = [&]( const QgsPoint &point, const Plane &local ) {
      if ( neighborhood.size() < 14 || !canFit( local ) || local.normal[2] >= MinimumUpwardNormal || local.minorSpread < 0.82 * cellSize )
        return false;
      const auto residual = [&]( const QgsPoint &sample ) {
        return std::abs( local.normal[0] * ( sample.x() - local.origin.x() ) + local.normal[1] * ( sample.y() - local.origin.y() )
                         + local.normal[2] * ( sample.z() - local.origin.z() ) );
      };
      const double tolerance = std::clamp( 0.40 * cellSize, 0.065, 0.18 );
      if ( residual( point ) > tolerance )
        return false;
      QVector<QgsPoint> support;
      for ( const auto &sample : std::as_const( neighborhood ) )
        if ( residual( sample ) <= tolerance )
          support.append( sample );
      if ( support.size() < 12 || support.size() < 0.66 * neighborhood.size() )
        return false;
      const auto panel = BuildingRoof::fitLocalRoofPlane( support );
      const auto levels = std::minmax_element( support.cbegin(), support.cend(), []( const auto &a, const auto &b ) { return a.z() < b.z(); } );
      return canFit( panel ) && panel.normal[2] < MinimumUpwardNormal && panel.minorSpread >= 0.75 * cellSize
             && panel.majorSpread >= 1.14 * cellSize && levels.second->z() - levels.first->z() >= std::max( 0.48, 3.4 * cellSize );
    };

    cloud.samples.reserve( ordered.size() );
    for ( int i = 0; i < ordered.size(); ++i )
    {
      if ( i % 128 == 0 && canceled() )
        return cloud;
      const Cell &key = ordered[i];
      const QgsPoint &point = voxels.at( key );
      neighborhoodAt( key, point );
      const auto local = neighborhood.size() >= 6 ? BuildingRoof::fitLocalRoofPlane( neighborhood ) : Plane{};
      if ( canFit( local ) && local.normal[2] >= MinimumUpwardNormal )
      {
        if ( diagnostics )
          capturePoint( diagnostics->roofPoints, point, stride );
      }
      else
      {
        // Keep points without enough planar support for RANSAC.
        if ( confirmsFacade( point, local ) )
        {
          if ( diagnostics )
            capturePoint( diagnostics->steepPoints, point, stride );
          continue;
        }
        if ( diagnostics )
          capturePoint( diagnostics->unreliablePoints, point, stride );
      }
      cloud.samples.append( { point } );
    }
    return cloud;
  }

  using RowCell = std::array<qint64, 2>;

  QgsGeometry projectedCellCoverage( QVector<RowCell> cells, const QgsPointXY &origin, double cellSize )
  {
    if ( cells.isEmpty() )
      return {};
    std::sort( cells.begin(), cells.end() );
    cells.erase( std::unique( cells.begin(), cells.end() ), cells.end() );
    QVector<QgsGeometry> strips;
    for ( int i = 0; i < cells.size(); )
    {
      const auto [row, firstColumn] = cells[i];
      qint64 lastColumn = firstColumn;
      ++i;
      while ( i < cells.size() && cells[i][0] == row && cells[i][1] == lastColumn + 1 )
        lastColumn = cells[i++][1];
      const double left = origin.x() + firstColumn * cellSize;
      const double right = origin.x() + ( lastColumn + 1 ) * cellSize;
      const double bottom = origin.y() + row * cellSize;
      const double top = origin.y() + ( row + 1 ) * cellSize;
      strips.append( QgsGeometry::fromRect( QgsRectangle( left, bottom, right, top ) ) );
    }
    return QgsGeometry::unaryUnion( strips );
  }

  QgsGeometry projectedSupport( const RoofCloud &cloud, const QVector<QgsPoint> &points, bool fillSingleCells = false )
  {
    // Polygonize projected point support. Height and normal computations stay on the 3D cloud.
    QVector<RowCell> cells;
    cells.reserve( points.size() );
    for ( const QgsPoint &point : points )
      cells.append( RowCell{ static_cast<qint64>( std::floor( ( point.y() - cloud.origin.y() ) / cloud.cellSize ) ),
                             static_cast<qint64>( std::floor( ( point.x() - cloud.origin.x() ) / cloud.cellSize ) ) } );
    if ( fillSingleCells )
    {
      // Use observed cells on opposite sides of a one-cell gap. Filling by
      // row and column keeps a corner-only contact from widening into a bridge.
      const int observed = cells.size();
      const auto fill = [&]( int fixed, int along ) {
        std::sort( cells.begin(), cells.begin() + observed, [&]( const RowCell &a, const RowCell &b ) {
          return a[fixed] == b[fixed] ? a[along] < b[along] : a[fixed] < b[fixed];
        } );
        for ( int i = 1; i < observed; ++i )
          if ( cells[i][fixed] == cells[i - 1][fixed] && cells[i][along] == cells[i - 1][along] + 2 )
          {
            auto missing = cells[i];
            --missing[along];
            cells.append( missing );
          }
      };
      fill( 0, 1 );
      fill( 1, 0 );
    }
    return projectedCellCoverage( std::move( cells ), cloud.origin, cloud.cellSize );
  }

  QgsGeometry outline( const RoofCloud &cloud, const QVector<QgsPoint> &points )
  {
    const QgsGeometry support = projectedSupport( cloud, points );
    // Close gaps on the order of the local sampling interval before tracing the outline.
    const double gap = 0.80 * cloud.cellSize;
    const QgsGeometry closed = support.buffer( gap, 4 ).buffer( -gap, 4 );
    return closed.isEmpty() ? support : closed;
  }

  int rootOf( QVector<int> &parents, int i )
  {
    while ( parents[i] != i )
    {
      parents[i] = parents[parents[i]];
      i = parents[i];
    }
    return i;
  }

  QVector<QgsGeometry> polygons( QgsGeometry geometry )
  {
    if ( geometry.type() == Qgis::GeometryType::Unknown )
      geometry.convertGeometryCollectionToSubclass( Qgis::GeometryType::Polygon );
    return geometry.type() == Qgis::GeometryType::Polygon ? geometry.asGeometryCollection() : QVector<QgsGeometry>{};
  }

  bool hasUsableSize( const QgsGeometry &geometry, double cellSize, double minimumBoxFill = 0.33 )
  {
    const double area = geometry.area();
    if ( area < std::max( 0.55, 8.0 * cellSize * cellSize ) || !geometry.isGeosValid() )
      return false;
    double boxArea = 0.0, angle = 0.0, width = 0.0, height = 0.0;
    geometry.orientedMinimumBoundingBox( boxArea, angle, width, height );
    return std::min( width, height ) >= std::max( 0.42, 1.75 * cellSize ) && area >= minimumBoxFill * boxArea;
  }

  struct Surface
  {
    int planeId;
    QgsGeometry shape;
    QgsGeometry boundary;
    Plane plane;
    QVector<QgsPoint> points;
    double low;
    double high;
  };

  double heightAt( const Plane &plane, const QgsPointXY &xy )
  {
    return plane.origin.z() - ( plane.normal[0] * ( xy.x() - plane.origin.x() )
                               + plane.normal[1] * ( xy.y() - plane.origin.y() ) ) / plane.normal[2];
  }

  class OcclusionEvidence
  {
    public:
      struct Returns
      {
        bool onPlane = false;
        bool lower = false;
      };

      struct Samples
      {
        int total = 0;
        int below = 0;
      };

      OcclusionEvidence( const RoofCloud &cloud, const std::function<bool()> &canceled )
        : mCloud( cloud )
      {
        for ( int i = 0; i < cloud.samples.size() && !canceled(); ++i )
          mCells[cell( QgsPointXY( cloud.samples[i].point ) )].append( i );
      }

      Returns returnsAt( double x, double y, double radius, const Plane &plane, const QgsGeos &domain ) const
      {
        const Cell first = cell( QgsPointXY( x - radius, y - radius ) );
        const Cell last = cell( QgsPointXY( x + radius, y + radius ) );
        const double radiusSquared = radius * radius;
        const double clearance = heightClearance();
        Returns returns;
        for ( qint64 row = first[1]; row <= last[1]; ++row )
        {
          for ( qint64 column = first[0]; column <= last[0]; ++column )
          {
            const auto it = mCells.find( { column, row, 0 } );
            if ( it == mCells.end() )
              continue;
            for ( int index : it->second )
            {
              const QgsPoint &point = mCloud.samples[index].point;
              const double dx = point.x() - x, dy = point.y() - y;
              if ( dx * dx + dy * dy > radiusSquared )
                continue;
              if ( !domain.contains( point.x(), point.y() ) )
                continue;
              const double residual = point.z() - heightAt( plane, QgsPointXY( point ) );
              returns.onPlane |= std::abs( residual ) <= clearance;
              returns.lower |= residual < -clearance;
            }
          }
        }
        return returns;
      }

      Samples sample( const QgsGeometry &gap, const Plane &surface ) const
      {
        if ( gap.isEmpty() )
          return {};
        const QgsRectangle bounds = gap.boundingBox();
        const double step = std::max( { 0.16, 1.05 * mCloud.cellSize, std::sqrt( bounds.area() / 1400.0 ) } );
        const double radius = 1.45 * mCloud.cellSize;
        QgsGeos inside( gap.constGet() );
        inside.prepareGeometry();
        Samples observations;
        for ( double y = bounds.yMinimum() + 0.5 * step; y < bounds.yMaximum(); y += step )
        {
          for ( double x = bounds.xMinimum() + 0.5 * step; x < bounds.xMaximum(); x += step )
          {
            if ( !inside.contains( x, y ) )
              continue;
            ++observations.total;
            const Returns returns = returnsAt( x, y, radius, surface, inside );
            observations.below += returns.lower && !returns.onPlane;
          }
        }
        return observations;
      }

      double heightClearance() const { return std::max( 0.18, 0.75 * mCloud.cellSize ); }

    private:
      Cell cell( const QgsPointXY &point ) const
      {
        return { static_cast<qint64>( std::floor( ( point.x() - mCloud.origin.x() ) / mCloud.cellSize ) ),
                 static_cast<qint64>( std::floor( ( point.y() - mCloud.origin.y() ) / mCloud.cellSize ) ), 0 };
      }

      const RoofCloud &mCloud;
      std::unordered_map<Cell, QVector<int>, CellHash> mCells;
  };

  void recoverRoofPlanePoints( BuildingRoof::RoofPlaneSegmentation &segmentation, const RoofCloud &cloud, double tolerance,
                               const std::function<bool()> &canceled )
  {
    auto &segments = segmentation.segments;
    const auto cell = [&]( const QgsPoint &point ) -> Cell {
      return { static_cast<qint64>( std::floor( ( point.x() - cloud.origin.x() ) / cloud.cellSize ) ),
               static_cast<qint64>( std::floor( ( point.y() - cloud.origin.y() ) / cloud.cellSize ) ), 0 };
    };
    std::unordered_map<Cell, QVector<int>, CellHash> nearbyPlanes;
    QVector<bool> established( segments.size(), false );
    for ( int i = 0; i < segments.size(); ++i )
    {
      if ( canceled() )
        return;
      const auto &segment = segments[i];
      if ( segment.points.size() < minimumRoofPatchPoints || segment.normalZ < MinimumUpwardNormal )
        continue;
      established[i] = true;
      for ( const auto &point : segment.points )
      {
        auto &ids = nearbyPlanes[cell( point )];
        if ( ids.isEmpty() || ids.last() != i )
          ids.append( i );
      }
    }

    const auto distance = [&]( const QgsPoint &point, int id ) {
      const auto &segment = segments[id];
      const auto &origin = segment.planeOrigin;
      return std::abs( segment.normalX * ( point.x() - origin.x() ) + segment.normalY * ( point.y() - origin.y() )
                       + segment.normalZ * ( point.z() - origin.z() ) );
    };
    QVector<QVector<QgsPoint>> assigned( segments.size() );
    QVector<QgsPoint> unclassified;
    const auto assign = [&]( const QgsPoint &point, int incumbent ) {
      const int original = incumbent >= 0 && established[incumbent] ? incumbent : -1;
      int best = original, flat = -1;
      const double oldDistance = original >= 0 ? distance( point, original ) : tolerance;
      double lowest = original < 0 ? tolerance : oldDistance - 0.15 * tolerance;
      double flatDistance = 0.41 * tolerance;
      const bool steepFragment = original >= 0 && segments[original].normalZ < 0.93;
      const auto key = cell( point );
      const int radius = steepFragment ? 2 : 1;
      for ( int dy = -radius; dy <= radius; ++dy )
        for ( int dx = -radius; dx <= radius; ++dx )
        {
          const auto found = nearbyPlanes.find( { key[0] + dx, key[1] + dy, 0 } );
          if ( found == nearbyPlanes.end() )
            continue;
          for ( int id : found->second )
          {
            if ( id == original )
              continue;
            const double residual = distance( point, id );
            if ( std::abs( dx ) <= 1 && std::abs( dy ) <= 1 && residual < lowest
                 && ( original < 0 || oldDistance > 0.62 * tolerance ) )
            {
              lowest = residual;
              best = id;
            }
            // A narrow tilted fit can take returns from either level of a
            // step. Favor a well-supported level when its local height agrees.
            if ( steepFragment && segments[id].normalZ >= 0.9985 && segments[id].points.size() >= 3 * segments[original].points.size()
                 && residual < flatDistance )
            {
              flat = id;
              flatDistance = residual;
            }
          }
        }
      if ( flat >= 0 && ( best == original || flatDistance < distance( point, best ) ) )
        best = flat;
      if ( best >= 0 )
        assigned[best].append( point );
      else
        unclassified.append( point );
    };
    for ( int i = 0; i < segments.size(); ++i )
    {
      if ( canceled() )
        return;
      for ( const auto &point : segments[i].points )
        assign( point, i );
    }
    for ( int i = 0; i < segmentation.unclassifiedPoints.size(); ++i )
    {
      if ( i % 1024 == 0 && canceled() )
        return;
      assign( segmentation.unclassifiedPoints[i], -1 );
    }

    QVector<BuildingRoof::RoofPlaneSegment> supported;
    for ( int i = 0; i < segments.size(); ++i )
    {
      auto &points = assigned[i];
      if ( points.size() < minimumRoofPatchPoints )
      {
        unclassified += points;
        continue;
      }
      auto &segment = segments[i];
      const auto plane = BuildingRoof::fitLocalRoofPlane( points );
      if ( plane.success && plane.normal[2] >= MinimumUpwardNormal && plane.rmse <= tolerance )
      {
        segment.normalX = plane.normal[0];
        segment.normalY = plane.normal[1];
        segment.normalZ = plane.normal[2];
        segment.planeOrigin = plane.origin;
      }
      segment.points = std::move( points );
      supported.append( std::move( segment ) );
    }
    segments = std::move( supported );
    segmentation.unclassifiedPoints = std::move( unclassified );
  }

  QVector<QVector<QgsPoint>> measuredPatches( BuildingRoof::RoofPlaneSegment &segment, const RoofCloud &cloud )
  {
    const double cellSize = cloud.cellSize;
    const double gradient = std::hypot( segment.normalX, segment.normalY ) / segment.normalZ;
    const double maximumGap = std::max( 0.18, 1.65 * cellSize * gradient );
    std::sort( segment.points.begin(), segment.points.end(), []( const QgsPoint &a, const QgsPoint &b ) { return a.z() < b.z(); } );
    QVector<QVector<QgsPoint>> bands;
    for ( const auto &point : std::as_const( segment.points ) )
    {
      if ( bands.isEmpty() || point.z() - bands.last().last().z() > maximumGap )
        bands.append( QVector<QgsPoint>() );
      bands.last().append( point );
    }

    QVector<QVector<QgsPoint>> parts;
    for ( auto &band : bands )
    {
      if ( band.size() < minimumRoofPatchPoints )
      {
        parts.append( std::move( band ) );
        continue;
      }
      // A narrow sampling gap can be closed within one fit. An isolated
      // corner or a one-cell neck still needs solid support on both sides.
      auto cores = polygons( projectedSupport( cloud, band, true ).buffer( -0.58 * cellSize, 3 ) );
      cores.erase( std::remove_if( cores.begin(), cores.end(), [&]( const QgsGeometry &core ) {
        return core.area() < 3.0 * cellSize * cellSize;
      } ), cores.end() );
      if ( cores.size() < 2 )
      {
        parts.append( std::move( band ) );
        continue;
      }
      QVector<QVector<QgsPoint>> separated( cores.size() );
      for ( const auto &point : std::as_const( band ) )
      {
        const auto xy = QgsGeometry::fromPointXY( QgsPointXY( point ) );
        int nearest = 0;
        double distance = std::numeric_limits<double>::infinity();
        for ( int i = 0; i < cores.size(); ++i )
        {
          const double toCore = cores[i].distance( xy );
          if ( toCore >= 0.0 && toCore < distance )
          {
            nearest = i;
            distance = toCore;
          }
        }
        separated[nearest].append( point );
      }
      parts += separated;
    }
    return parts;
  }

  void mergeSmallRansacSurfaces( QVector<Surface> &surfaces, const QgsGeometry &footprint,
                                 const std::function<bool()> &canceled )
  {
    constexpr double MinimumAreaRatio = 0.02;
    const auto components = polygons( footprint );
    QVector<int> componentIds( surfaces.size(), -1 );
    QVector<bool> small( surfaces.size(), false );
    for ( int i = 0; i < surfaces.size(); ++i )
    {
      const auto interior = surfaces[i].shape.pointOnSurface();
      for ( int j = 0; j < components.size(); ++j )
        if ( components[j].contains( interior ) )
        {
          componentIds[i] = j;
          small[i] = surfaces[i].shape.area() < MinimumAreaRatio * components[j].area();
          break;
        }
    }
    for ( int i = 0; i < surfaces.size(); ++i )
    {
      if ( canceled() )
        return;
      if ( !small[i] )
        continue;
      auto &source = surfaces[i];
      int nearest = -1;
      double distance = std::numeric_limits<double>::infinity();
      QgsGeometry combined;
      for ( int j = 0; j < surfaces.size(); ++j )
      {
        if ( small[j] || componentIds[j] != componentIds[i] )
          continue;
        const auto &target = surfaces[j];
        const double gap = source.shape.distance( target.shape );
        if ( gap < 0.0 || gap >= distance )
          continue;
        auto shape = target.shape.combine( source.shape );
        if ( shape.isEmpty() || shape.type() != Qgis::GeometryType::Polygon || !shape.isGeosValid() )
          continue;
        nearest = j;
        distance = gap;
        combined = std::move( shape );
      }
      if ( nearest < 0 )
        continue;
      auto &target = surfaces[nearest];
      target.shape = std::move( combined );
      target.boundary = QgsGeometry( target.shape.constGet()->boundary() );
      target.points += source.points;
      target.low = std::min( target.low, source.low );
      target.high = std::max( target.high, source.high );
      source.shape = {};
    }
    surfaces.erase( std::remove_if( surfaces.begin(), surfaces.end(), []( const auto &surface ) {
      return surface.shape.isEmpty();
    } ), surfaces.end() );
  }

  QVector<Surface> roofSurfaces( const RoofCloud &cloud, const QgsGeometry &footprint,
                                 BuildingRoof::RoofPlaneSegmentation segmentation,
                                 const std::function<bool()> &canceled, RoofRegions::DiagnosticSegmentation *diagnostics )
  {
    QVector<Surface> surfaces;
    int stride = 1;
    if ( diagnostics )
    {
      qsizetype count = segmentation.unclassifiedPoints.size();
      for ( const auto &segment : std::as_const( segmentation.segments ) )
        count += segment.points.size();
      stride = diagnosticStride( count );
      for ( const QgsPoint &point : std::as_const( segmentation.unclassifiedPoints ) )
        capturePoint( diagnostics->unclassified, point, stride );
    }
    // The segmenter can return several spatial components with the same
    // fitted plane ID. Trace their measured support together before looking
    // for seams between different planes.
    QHash<int, int> indexByPlane;
    QVector<BuildingRoof::RoofPlaneSegment> fittedPlanes;
    for ( auto &segment : segmentation.segments )
    {
      if ( canceled() )
        return {};
      if ( segment.normalZ < MinimumUpwardNormal )
        continue;
      const auto found = indexByPlane.constFind( segment.id );
      if ( found == indexByPlane.cend() )
      {
        indexByPlane.insert( segment.id, fittedPlanes.size() );
        fittedPlanes.append( std::move( segment ) );
      }
      else
        fittedPlanes[found.value()].points += segment.points;
    }
    for ( auto &segment : fittedPlanes )
    {
      if ( canceled() )
        return {};
      auto portions = measuredPatches( segment, cloud );
      for ( auto &portion : portions )
      {
        const auto shape = outline( cloud, portion ).intersection( footprint );
        const auto patches = polygons( shape );
        for ( const auto &patch : patches )
        {
          QVector<QgsPoint> points;
          if ( patches.size() == 1 )
            points = std::move( portion );
          else
          {
            QgsGeos domain( patch.constGet() );
            domain.prepareGeometry();
            for ( const auto &point : std::as_const( portion ) )
              if ( domain.intersects( &point ) )
                points.append( point );
          }
          if ( points.size() < minimumRoofPatchPoints )
          {
            if ( diagnostics )
              for ( const auto &point : std::as_const( points ) )
                capturePoint( diagnostics->unclassified, point, stride );
            continue;
          }

          Plane plane = BuildingRoof::fitLocalRoofPlane( points );
          if ( !plane.success || plane.normal[2] < MinimumUpwardNormal || plane.minorSpread < 0.15 * cloud.cellSize
               || plane.rmse > 0.40 * plane.minorSpread )
          {
            plane = {};
            plane.origin = segment.planeOrigin;
            plane.normal[0] = segment.normalX;
            plane.normal[1] = segment.normalY;
            plane.normal[2] = segment.normalZ;
            if ( plane.normal[2] < MinimumUpwardNormal )
              continue;
          }
          const auto heights = std::minmax_element( points.cbegin(), points.cend(), []( const QgsPoint &a, const QgsPoint &b ) { return a.z() < b.z(); } );
          const double low = heights.first->z(), high = heights.second->z();
          surfaces.append( { segment.id, patch, QgsGeometry( patch.constGet()->boundary() ), plane, std::move( points ), low, high } );
        }
      }
    }
    mergeSmallRansacSurfaces( surfaces, footprint, canceled );
    if ( canceled() )
      return {};
    if ( diagnostics )
      for ( const auto &surface : std::as_const( surfaces ) )
      {
        RoofRegions::DiagnosticPlane snapshot{ surface.planeId, surface.shape, {} };
        for ( const auto &point : surface.points )
          capturePoint( snapshot.points, point, stride );
        diagnostics->planes.append( std::move( snapshot ) );
      }
    return surfaces;
  }

  bool coversEaves( const QgsGeometry &part, const QgsGeometry &shape, double reach )
  {
    if ( shape.intersection( part ).area() < 0.67 * part.area() )
      return false;
    const QgsPolygonXY polygon = part.asPolygon();
    if ( polygon.isEmpty() )
      return false;
    const QgsPolylineXY &ring = polygon.first();
    const QgsGeometry near = shape.buffer( reach, 4 );
    const QgsGeometry edge = QgsGeometry::fromPolylineXY( ring );
    const double perimeter = edge.length();
    if ( edge.intersection( near ).length() < 0.84 * perimeter )
      return false;
    for ( int i = 1; i < ring.size(); ++i )
    {
      const double length = ring[i - 1].distance( ring[i] );
      if ( length < std::max( 2.0 * reach, 0.08 * perimeter ) )
        continue;
      const QgsGeometry side = QgsGeometry::fromPolylineXY( { ring[i - 1], ring[i] } );
      if ( side.intersection( near ).length() < 0.68 * length )
        return false;
    }
    return true;
  }

  struct FittedLine
  {
    QgsPointXY center;
    double x;
    double y;
  };

  bool intersectLines( const FittedLine &a, const FittedLine &b, QgsPointXY &corner )
  {
    const double determinant = a.x * b.y - a.y * b.x;
    if ( std::abs( determinant ) <= 0.10 * std::hypot( a.x, a.y ) * std::hypot( b.x, b.y ) )
      return false;
    const double t = ( ( b.center.x() - a.center.x() ) * b.y - ( b.center.y() - a.center.y() ) * b.x ) / determinant;
    corner = QgsPointXY( a.center.x() + t * a.x, a.center.y() + t * a.y );
    return true;
  }

  FittedLine fitEdge( const QgsPolylineXY &ring, int from, int to, const QgsPointXY &a, const QgsPointXY &b )
  {
    const int count = ring.size() - 1;
    const int spacing = ( to - from + count ) % count;
    if ( from < 0 || to < 0 || spacing < 2 )
      return { a, b.x() - a.x(), b.y() - a.y() };
    double x = 0.0, y = 0.0, xx = 0.0, xy = 0.0, yy = 0.0;
    for ( int j = 0; j <= spacing; ++j )
    {
      const QgsPointXY &point = ring[( from + j ) % count];
      const double u = point.x() - a.x(), v = point.y() - a.y();
      x += u;
      y += v;
      xx += u * u;
      xy += u * v;
      yy += v * v;
    }
    const double n = spacing + 1;
    const double angle = 0.5 * std::atan2( 2.0 * ( xy - x * y / n ), xx - yy - ( x * x - y * y ) / n );
    return { QgsPointXY( a.x() + x / n, a.y() + y / n ), std::cos( angle ), std::sin( angle ) };
  }


  struct BoundaryEdge
  {
    FittedLine line;
    double length;
    double outside;
  };

  QgsPolylineXY withoutCollinearCorners( const QgsPolylineXY &ring, double deviation = 0.0 )
  {
    if ( ring.size() <= 4 )
      return ring;
    constexpr double tolerance = 1e-7;
    QgsPolylineXY corners;
    const int count = ring.size() - 1;
    for ( int i = 0; i < count; ++i )
    {
      const QgsPointXY &a = ring[( i + count - 1 ) % count], &b = ring[i], &c = ring[( i + 1 ) % count];
      const double dx = c.x() - a.x(), dy = c.y() - a.y();
      const double x = b.x() - a.x(), y = b.y() - a.y();
      const double dot = x * dx + y * dy;
      const bool straight = deviation > 0.0 && dot - ( x * x + y * y ) >= 0.984807753 * a.distance( b ) * b.distance( c ); // 10 degrees
      if ( dx * dx + dy * dy > tolerance * tolerance && dot >= 0.0 && dot <= dx * dx + dy * dy
           && std::abs( dx * y - dy * x ) <= ( straight ? deviation : tolerance ) * std::hypot( dx, dy ) )
        continue;
      corners.append( b );
    }
    if ( corners.size() < 3 )
      return ring;
    corners.append( corners.first() );
    return corners;
  }

  QVector<BoundaryEdge> ringEdges( const QgsPolylineXY &ring )
  {
    if ( ring.size() < 4 )
      return {};
    const QgsPointXY &origin = ring.first();
    double signedArea = 0.0;
    for ( int i = 1; i < ring.size(); ++i )
      signedArea += ( ring[i - 1].x() - origin.x() ) * ( ring[i].y() - origin.y() )
                    - ( ring[i - 1].y() - origin.y() ) * ( ring[i].x() - origin.x() );
    QVector<BoundaryEdge> edges;
    for ( int i = 1; i < ring.size(); ++i )
    {
      const QgsPointXY &a = ring[i - 1], &b = ring[i];
      const double length = a.distance( b );
      const double divisor = std::max( 1e-9, length );
      edges.append( BoundaryEdge{ { a, ( b.x() - a.x() ) / divisor, ( b.y() - a.y() ) / divisor },
                                   length, signedArea > 0.0 ? 1.0 : -1.0 } );
    }
    return edges;
  }

  double linePosition( const FittedLine &line, const QgsPointXY &point )
  {
    return line.x * ( point.x() - line.center.x() ) + line.y * ( point.y() - line.center.y() );
  }

  double lineDistance( const FittedLine &line, const QgsPointXY &point )
  {
    return std::abs( line.x * ( point.y() - line.center.y() ) - line.y * ( point.x() - line.center.x() ) );
  }

  QgsPointXY pointOnLine( const FittedLine &line, double position )
  {
    return QgsPointXY( line.center.x() + position * line.x, line.center.y() + position * line.y );
  }

  QgsPointXY closestAxis( const QVector<QgsPointXY> &directions, double x, double y )
  {
    const double length = std::hypot( x, y );
    double best = 0.9961946981 * length; // Guide only within 5 degrees. Otherwise fit the measured line.
    QgsPointXY axis;
    for ( const QgsPointXY &direction : directions )
    {
      for ( const QgsPointXY &candidate : { direction, QgsPointXY( -direction.y(), direction.x() ) } )
      {
        const double alignment = x * candidate.x() + y * candidate.y();
        if ( std::abs( alignment ) > best )
        {
          best = std::abs( alignment );
          axis = alignment > 0.0 ? candidate : QgsPointXY( -candidate.x(), -candidate.y() );
        }
      }
    }
    return axis;
  }

  std::optional<FittedLine> fitGuidedSide( const QgsPolylineXY &ring, int from, int to,
                                          const QVector<QgsPointXY> &directions, double deviation )
  {
    const int count = ring.size() - 1;
    const int steps = ( to - from + count ) % count;
    const QgsPointXY &first = ring[from], &last = ring[to];
    const QgsPointXY axis = closestAxis( directions, last.x() - first.x(), last.y() - first.y() );
    if ( steps == 0 || ( axis.x() == 0.0 && axis.y() == 0.0 ) )
      return std::nullopt;

    const FittedLine baseline{ first, axis.x(), axis.y() };
    const auto offset = [&baseline]( const QgsPointXY &p ) {
      return baseline.x * ( p.y() - baseline.center.y() ) - baseline.y * ( p.x() - baseline.center.x() );
    };
    const double span = linePosition( baseline, last );
    if ( span <= 0.0 )
      return std::nullopt;
    // A long chord must also follow the intermediate samples. Matching the
    // bearing of its endpoints alone can erase a genuine change of direction.
    deviation = std::min( deviation, 0.10 + 0.05 * span );

    QVector<QPair<double, double>> offsets;
    double weight = 0.0, backward = 0.0, minimum = 0.0, maximum = 0.0;
    for ( int i = 0; i < steps; ++i )
    {
      const QgsPointXY &a = ring[( from + i ) % count], &b = ring[( from + i + 1 ) % count];
      const double advance = linePosition( baseline, b ) - linePosition( baseline, a );
      const double u = offset( a ), v = offset( b ), length = std::abs( advance );
      minimum = std::min( { minimum, u, v } );
      maximum = std::max( { maximum, u, v } );
      if ( length <= 1e-8 )
        continue;
      offsets.append( qMakePair( 0.5 * ( u + v ), length ) );
      weight += length;
      backward += std::max( 0.0, -advance );
    }
    if ( offsets.isEmpty() || backward > 0.16 * span + 0.15 * deviation )
      return std::nullopt;

    // Use projected edge length as the weight, so raster stair steps and densely sampled corners do not dominate.
    std::sort( offsets.begin(), offsets.end(), []( const auto &a, const auto &b ) { return a.first < b.first; } );
    double accumulated = 0.0, median = 0.0;
    for ( const auto &sample : std::as_const( offsets ) )
    {
      accumulated += sample.second;
      if ( accumulated >= 0.5 * weight )
      {
        median = sample.first;
        break;
      }
    }
    const double supported = std::accumulate( offsets.cbegin(), offsets.cend(), 0.0, [&]( double total, const auto &sample ) {
      return total + ( std::abs( sample.first - median ) <= deviation ? sample.second : 0.0 );
    } );
    if ( supported < 0.81 * weight || std::max( median - minimum, maximum - median ) > 2.1 * deviation
         || std::max( std::abs( median ), std::abs( offset( last ) - median ) ) > 1.25 * deviation )
      return std::nullopt;
    return FittedLine{ QgsPointXY( first.x() - axis.y() * median, first.y() + axis.x() * median ), axis.x(), axis.y() };
  }

  QgsPolylineXY fitRegionRing( const QgsPolylineXY &original, const QgsPolylineXY &rough,
                               const QVector<QgsPointXY> &directions, double deviation, bool combineSides )
  {
    QVector<int> corners;
    for ( int i = 0; i + 1 < rough.size(); ++i )
    {
      const int index = original.indexOf( rough[i] );
      if ( index < 0 )
        return rough;
      corners.append( index );
    }
    if ( corners.size() < 3 )
      return rough;

    while ( combineSides && corners.size() > 3 )
    {
      const int count = corners.size();
      int bestStart = -1, bestSpan = 1;
      for ( int i = 0; i < count; ++i )
      {
        for ( int span = std::min( 8, count - 2 ); span > bestSpan; --span )
        {
          const int from = corners[i], to = corners[( i + span ) % count];
          if ( original[from].distance( original[to] ) < 1.85 * deviation || !fitGuidedSide( original, from, to, directions, deviation ) )
            continue;
          bestStart = i;
          bestSpan = span;
          break;
        }
      }
      if ( bestStart < 0 )
        break;
      QVector<int> retained;
      for ( int i = 0; i < count; ++i )
      {
        const int index = ( i - bestStart + count ) % count;
        if ( index == 0 || index >= bestSpan )
          retained.append( corners[i] );
      }
      corners = std::move( retained );
    }

    QVector<FittedLine> lines;
    for ( int i = 0; i < corners.size(); ++i )
    {
      const int from = corners[i], to = corners[( i + 1 ) % corners.size()];
      const auto guided = fitGuidedSide( original, from, to, directions, deviation );
      lines.append( guided ? *guided : fitEdge( original, from, to, original[from], original[to] ) );
    }

    // Replace a short chamfer by the intersection of the adjacent sides.
    const double bevel = std::clamp( deviation, 0.30, 0.60 );
    for ( int i = lines.size() - 1; i >= 0 && lines.size() > 4; --i )
    {
      const int next = ( i + 1 ) % lines.size();
      const auto &a = lines[( i + lines.size() - 1 ) % lines.size()], &b = lines[next];
      QgsPointXY join;
      if ( original[corners[i]].distance( original[corners[next]] ) <= bevel
           && std::abs( a.x * b.x + a.y * b.y ) <= 0.174 * std::hypot( a.x, a.y ) * std::hypot( b.x, b.y )
           && intersectLines( a, b, join ) && join.distance( original[corners[i]] ) <= bevel
           && join.distance( original[corners[next]] ) <= bevel )
      {
        lines.removeAt( i );
        corners.removeAt( i );
      }
    }
    QgsPolylineXY fitted;
    for ( int i = 0; i < corners.size(); ++i )
    {
      const QgsPointXY &existing = original[corners[i]];
      QgsPointXY corner;
      const auto &previous = lines[( i + lines.size() - 1 ) % lines.size()];
      const auto &next = lines[i];
      if ( intersectLines( previous, next, corner ) && corner.distance( existing ) <= 2.0 * deviation )
        fitted.append( corner );
      else
        fitted.append( existing );
    }
    fitted.append( fitted.first() );
    return withoutCollinearCorners( fitted, std::clamp( deviation, 0.30, 0.50 ) );
  }

  QgsGeometry regularized( const QgsGeometry &shape, double cellSize, const QVector<QgsPointXY> &directions = {} )
  {
    const QgsGeometry cleaned = shape.removeInteriorRings( std::max( 0.42, 5.0 * cellSize * cellSize ) );
    const QgsPolygonXY original = cleaned.asPolygon();
    if ( original.isEmpty() )
      return shape;

    double boxArea = 0.0, angle = 0.0, width = 0.0, height = 0.0;
    cleaned.orientedMinimumBoundingBox( boxArea, angle, width, height );
    const double tolerance = std::min( std::clamp( 4.35 * cellSize, 0.38, 1.50 ), 0.29 * std::min( width, height ) );
    const double area = cleaned.area();
    const auto isFaithful = [&]( const QgsGeometry &candidate ) {
      return !candidate.isEmpty() && candidate.asPolygon().size() == original.size() && candidate.isGeosValid()
             && candidate.intersection( cleaned ).area() >= 0.80 * std::max( area, candidate.area() );
    };
    QgsGeometry simplified = cleaned;
    for ( double fraction : { 1.0, 0.85, 0.63, 0.45, 0.30 } )
    {
      const QgsGeometry candidate = cleaned.simplify( fraction * tolerance );
      if ( isFaithful( candidate ) )
      {
        simplified = candidate;
        break;
      }
    }

    if ( directions.isEmpty() )
      return simplified;
    QgsPolygonXY polygon = original; // Keep the openings represented by the original rings.
    const QgsPolylineXY rough = simplified.asPolygon().first();
    for ( bool combine : { true, false } )
    {
      polygon[0] = fitRegionRing( original.first(), rough, directions, tolerance, combine );
      const QgsGeometry fitted = QgsGeometry::fromPolygonXY( polygon );
      if ( isFaithful( fitted ) )
        return fitted;
    }
    polygon[0] = rough;
    const QgsGeometry fitted = QgsGeometry::fromPolygonXY( polygon );
    return isFaithful( fitted ) ? fitted : cleaned;
  }

  QVector<QgsGeometry> excludedContourFits( const QgsGeometry &excluded, double cellSize, const QVector<QgsPointXY> &directions )
  {
    const QgsPolygonXY original = excluded.asPolygon();
    if ( original.isEmpty() || original.first().size() <= 5 )
      return {};
    const double tolerance = std::clamp( 2.2 * cellSize, 0.30, 0.90 );
    const double area = excluded.area();
    QVector<QPair<int, QgsGeometry>> accepted;
    const auto check = [&]( QgsGeometry fit ) {
      const QgsPolygonXY polygon = fit.asPolygon();
      if ( polygon.size() != original.size() || polygon.first().size() >= original.first().size() || !fit.isGeosValid() )
        return;
      const double displacement = fit.hausdorffDistance( excluded );
      if ( displacement >= 0.0 && displacement <= tolerance && fit.intersection( excluded ).area() >= 0.91 * area )
        accepted.append( qMakePair( polygon.first().size(), std::move( fit ) ) );
    };
    check( regularized( excluded, cellSize, directions ) );
    // Keep fallback contours that follow the measured direction when a principal-axis fit moves a corner too far.
    for ( double fraction : { 1.0, 0.66, 0.40, 0.23, 0.12 } )
      check( excluded.simplify( fraction * tolerance ) );
    std::stable_sort( accepted.begin(), accepted.end(), []( const auto &a, const auto &b ) { return a.first < b.first; } );
    QVector<QgsGeometry> fits;
    for ( auto &entry : accepted )
      fits.append( std::move( entry.second ) );
    return fits;
  }

  QgsGeometry fitExcludedContour( const QgsGeometry &excluded, double cellSize, const QVector<QgsPointXY> &directions )
  {
    const auto fits = excludedContourFits( excluded, cellSize, directions );
    return fits.isEmpty() ? excluded : fits.first();
  }

  QgsGeometry fitInteriorRings( const QgsGeometry &shape, double cellSize, const QVector<QgsPointXY> &directions,
                                const QgsGeometry *footprint = nullptr )
  {
    QgsPolygonXY rings = shape.asPolygon();
    QgsGeometry result = shape;
    for ( int i = 1; i < rings.size(); ++i )
    {
      if ( rings[i].size() <= 5 )
        continue;
      const QgsGeometry hole = QgsGeometry::fromPolygonXY( { rings[i] } );
      if ( footprint && !footprint->contains( hole ) )
        continue;
      for ( const auto &contour : excludedContourFits( hole, cellSize, directions ) )
      {
        auto fitted = rings;
        fitted[i] = contour.asPolygon().first();
        const QgsGeometry candidate = QgsGeometry::fromPolygonXY( fitted );
        if ( !candidate.isGeosValid() )
          continue;
        rings = std::move( fitted );
        result = candidate;
        break;
      }
    }
    return result;
  }

  QgsGeometry fitLowerCutouts( const QVector<QgsGeometry> &protectedAreas, double cellSize, const QVector<QgsPointXY> &directions )
  {
    if ( protectedAreas.isEmpty() )
      return {};
    QVector<QgsGeometry> cutouts;
    for ( const auto &part : polygons( QgsGeometry::unaryUnion( protectedAreas ) ) )
      cutouts.append( fitInteriorRings( fitExcludedContour( part, cellSize, directions ), cellSize, directions ) );
    return cutouts.isEmpty() ? QgsGeometry() : QgsGeometry::unaryUnion( cutouts );
  }

  QgsGeometry fitBoundaryLines( QgsPolygonXY polygon, const QVector<BoundaryEdge> &edges,
                                const QVector<std::optional<FittedLine>> &targets, double movement )
  {
    QgsPolylineXY &ring = polygon.first();
    for ( int i = 0; i < edges.size(); ++i )
    {
      const int previous = ( i + edges.size() - 1 ) % edges.size();
      if ( !targets[previous] && !targets[i] )
        continue;
      const FittedLine &a = targets[previous] ? *targets[previous] : edges[previous].line;
      const FittedLine &b = targets[i] ? *targets[i] : edges[i].line;
      QgsPointXY corner;
      if ( !intersectLines( a, b, corner ) )
      {
        if ( targets[previous] && targets[i] && lineDistance( a, b.center ) > 1e-6 )
          return {};
        const FittedLine &line = targets[i] ? b : a;
        corner = pointOnLine( line, linePosition( line, ring[i] ) );
      }
      if ( corner.distance( ring[i] ) > movement )
        return {};
      ring[i] = corner;
    }
    ring.last() = ring.first();
    return QgsGeometry::fromPolygonXY( polygon );
  }

  struct OutlineAdjustment
  {
    QgsGeometry shape;
    QgsPolygonXY polygon;
    QVector<BoundaryEdge> edges;
    QVector<std::optional<FittedLine>> targets;
    double eavesTolerance;
  };

  OutlineAdjustment outlineAdjustment( const QgsGeometry &shape, double cellSize )
  {
    const QgsPolygonXY polygon = shape.asPolygon();
    if ( polygon.isEmpty() || polygon.first().size() < 4 )
      return { shape, {}, {}, {}, 0.0 };
    double area = 0.0, angle = 0.0, width = 0.0, height = 0.0;
    shape.orientedMinimumBoundingBox( area, angle, width, height );
    const auto edges = ringEdges( polygon.first() );
    const double tolerance = std::min( std::clamp( 4.0 * cellSize, 0.35, 1.20 ), 0.32 * std::min( width, height ) );
    return { shape, polygon, edges, QVector<std::optional<FittedLine>>( edges.size() ), tolerance };
  }

  QgsGeometry checkedBoundaryFit( const OutlineAdjustment &outline, const QVector<std::optional<FittedLine>> &targets,
                                  const QgsGeometry &building, const QgsGeometry &lowerAreas, double movement )
  {
    QgsGeometry fitted = fitBoundaryLines( outline.polygon, outline.edges, targets, movement );
    if ( fitted.isEmpty() || !fitted.isGeosValid() )
      return {};
    if ( !building.contains( fitted ) )
      fitted = fitted.intersection( building );
    if ( !lowerAreas.isEmpty() && fitted.intersects( lowerAreas ) )
      fitted = fitted.difference( lowerAreas );
    const QVector<QgsGeometry> parts = polygons( fitted );
    if ( parts.size() != 1 || !parts.first().isGeosValid()
         || parts.first().intersection( outline.shape ).area() < 0.80 * std::max( parts.first().area(), outline.shape.area() ) )
      return {};
    return parts.first();
  }

  double buildingEdgeScore( const BoundaryEdge &side, const BoundaryEdge &building, double tolerance )
  {
    if ( side.length <= 1e-6 || building.length <= 1e-6 )
      return -1.0;
    const auto last = pointOnLine( side.line, side.length );
    const double distance = std::max( lineDistance( building.line, side.line.center ), lineDistance( building.line, last ) );
    if ( distance > tolerance )
      return -1.0;
    const double a = linePosition( building.line, side.line.center ), b = linePosition( building.line, last );
    const double overlap = std::min( building.length, std::max( a, b ) ) - std::max( 0.0, std::min( a, b ) );
    if ( std::min( a, b ) < -tolerance || std::max( a, b ) > building.length + tolerance || overlap < 0.68 * side.length )
      return -1.0;
    return distance;
  }

  void snapBuildingEdges( OutlineAdjustment &outline, const QVector<BoundaryEdge> &buildingEdges,
                           const QgsGeometry &building, const QgsGeometry &lowerAreas )
  {
    const double tolerance = outline.eavesTolerance;
    QVector<int> matches( outline.edges.size(), -1 );
    for ( int i = 0; i < outline.edges.size(); ++i )
    {
      const BoundaryEdge &side = outline.edges[i];
      double nearest = tolerance;
      for ( int j = 0; j < buildingEdges.size(); ++j )
      {
        const BoundaryEdge &edge = buildingEdges[j];
        if ( std::abs( side.line.x * edge.line.x + side.line.y * edge.line.y ) < 0.990 )
          continue;
        const double distance = buildingEdgeScore( side, edge, nearest );
        if ( distance >= 0.0 )
        {
          nearest = distance;
          matches[i] = j;
        }
      }
    }

    QVector<int> adjusted;
    const auto measuredMatches = matches;
    auto targets = outline.targets;
    for ( int i = 0; i < matches.size(); ++i )
    {
      const int previous = measuredMatches[( i + matches.size() - 1 ) % matches.size()];
      const int next = measuredMatches[( i + 1 ) % matches.size()];
      if ( matches[i] < 0 && previous >= 0 && previous == next
           && outline.edges[i].length <= 2.0 * tolerance && buildingEdgeScore( outline.edges[i], buildingEdges[previous], tolerance ) >= 0.0 )
        matches[i] = previous;
      if ( matches[i] < 0 )
        continue;
      const auto &edge = buildingEdges[matches[i]];
      constexpr double clipOffset = 0.002; // Clip back to the exact footprint line after fitting the corners.
      targets[i] = FittedLine{ QgsPointXY( edge.line.center.x() + edge.outside * clipOffset * edge.line.y,
                                          edge.line.center.y() - edge.outside * clipOffset * edge.line.x ),
                               edge.line.x, edge.line.y };
      adjusted.append( i );
    }
    if ( adjusted.isEmpty() )
      return;
    const double movement = 2.4 * tolerance;
    QgsGeometry fitted = checkedBoundaryFit( outline, targets, building, lowerAreas, movement );
    if ( !fitted.isEmpty() )
    {
      outline.shape = fitted;
      outline.targets = std::move( targets );
      return;
    }

    // A difficult corner should never discard good matches along the other sides.
    std::stable_sort( adjusted.begin(), adjusted.end(), [&]( int a, int b ) { return outline.edges[a].length > outline.edges[b].length; } );
    for ( int edge : std::as_const( adjusted ) )
    {
      auto next = outline.targets;
      next[edge] = targets[edge];
      fitted = checkedBoundaryFit( outline, next, building, lowerAreas, movement );
      if ( !fitted.isEmpty() )
      {
        outline.shape = fitted;
        outline.targets = std::move( next );
      }
    }
  }

  QgsGeometry fitOuterFootprint( const QgsGeometry &footprint, const QgsGeometry &observed, double cellSize )
  {
    QVector<QgsGeometry> openings;
    for ( const QgsGeometry &part : polygons( observed ) )
    {
      const QgsPolygonXY rings = part.asPolygon();
      for ( int i = 1; i < rings.size(); ++i )
      {
        const QgsGeometry hole = QgsGeometry::fromPolygonXY( { rings[i] } );
        if ( hole.area() >= std::max( 0.40, 8.0 * cellSize * cellSize ) && footprint.contains( hole ) )
          openings.append( hole );
      }
    }
    return openings.isEmpty() ? footprint : footprint.difference( QgsGeometry::unaryUnion( openings ) );
  }

  enum class RegionPriority { Ordinary, Footprint };

  struct RegionCandidate
  {
    RoofRegions::Region region;
    Plane plane;
    int component;
    RegionPriority priority;
    QgsGeometry lowerAreas;
    bool hasPlane;
    int groupId;
    QSet<int> connectedGroups;
    bool hasLongEdge = false;
    QgsGeometry territory;
  };

  struct SurfaceGroup
  {
    int id = -1;
    QSet<int> neighbors;
    QVector<int> members;
    QgsGeometry shape;
    QgsGeometry envelope;
    bool contained = false;
    bool resample = false;
    QgsGeometry frustumOutline;
    int frustumTop = -1;
    QSet<int> frustumSeams;
  };

  QgsGeometry sharedContour( const Surface &a, const Surface &b, const QgsGeometry &footprint, double reach, double heightTolerance )
  {
    const QgsRectangle aBounds = a.shape.boundingBox();
    const QgsRectangle bBounds = b.shape.boundingBox();
    if ( !aBounds.buffered( reach ).intersects( bBounds ) || a.shape.distance( b.shape ) > reach )
      return {};

    const QgsGeometry commonBoundary = a.boundary.buffer( reach, 3 ).intersection( b.boundary.buffer( reach, 3 ) );
    if ( commonBoundary.isEmpty() )
      return {};

    const auto &pa = a.plane;
    const auto &pb = b.plane;
    const double gradientAX = -pa.normal[0] / pa.normal[2], gradientAY = -pa.normal[1] / pa.normal[2];
    const double gradientBX = -pb.normal[0] / pb.normal[2], gradientBY = -pb.normal[1] / pb.normal[2];
    const double dx = gradientAX - gradientBX, dy = gradientAY - gradientBY;
    const double magnitude = std::hypot( dx, dy );
    const double paddingA = heightTolerance + reach * std::hypot( gradientAX, gradientAY );
    const double paddingB = heightTolerance + reach * std::hypot( gradientBX, gradientBY );
    const double low = std::max( a.low - paddingA, b.low - paddingB );
    const double high = std::min( a.high + paddingA, b.high + paddingB );
    if ( low > high )
      return {};

    // For two sloping planes this is the locus at which the two contours have
    // the same XY and the same Z. Computing it directly includes horizontal
    // ridges, even when their elevation falls between ordinary contour levels.
    QgsGeometry intersectionLine;
    const bool nearlyCoplanar = magnitude < 0.10;
    if ( !nearlyCoplanar )
    {
      QgsRectangle both = aBounds;
      both.combineExtentWith( bBounds );
      const QgsPointXY center = both.center();
      const double offset = ( heightAt( pa, center ) - heightAt( pb, center ) ) / magnitude;
      const FittedLine line{ QgsPointXY( center.x() - offset * dx / magnitude, center.y() - offset * dy / magnitude ),
                             -dy / magnitude, dx / magnitude };
      const double length = std::hypot( both.width(), both.height() ) + reach;
      intersectionLine = QgsGeometry::fromPolylineXY( { pointOnLine( line, -length ), pointOnLine( line, length ) } )
                           .intersection( commonBoundary ).intersection( footprint );
    }
    const auto supported = [&]( QgsGeometry trace, const QgsGeometry *matchingEdge = nullptr ) {
      if ( trace.type() == Qgis::GeometryType::Unknown )
        trace.convertGeometryCollectionToSubclass( Qgis::GeometryType::Line );
      QVector<QgsGeometry> parts;
      const double minimumLength = std::max( 0.29, 0.72 * reach );
      const double step = std::max( 0.08, 0.28 * reach );
      for ( const QgsGeometry &part : trace.asGeometryCollection() )
      {
        const auto path = part.asPolyline();
        QgsPolylineXY run;
        const auto finish = [&] {
          if ( run.size() >= 2 )
          {
            const QgsGeometry segment = QgsGeometry::fromPolylineXY( run );
            if ( segment.length() >= minimumLength )
              parts.append( segment );
          }
          run.clear();
        };
        for ( int i = 1; i < path.size(); ++i )
        {
          const auto &p = path[i - 1], &q = path[i];
          const int count = std::max( 1, static_cast<int>( std::ceil( p.distance( q ) / step ) ) );
          const auto at = [&]( double t ) { return QgsPointXY( p.x() + t * ( q.x() - p.x() ), p.y() + t * ( q.y() - p.y() ) ); };
          for ( int k = 0; k < count; ++k )
          {
            const QgsPointXY sample = at( ( k + 0.5 ) / count );
            const double zA = heightAt( pa, sample ), zB = heightAt( pb, sample );
            if ( std::abs( zA - zB ) > heightTolerance || zA < low || zA > high || zB < low || zB > high )
            {
              finish();
              continue;
            }
            if ( matchingEdge )
            {
              QgsPointXY closest;
              int next = -1;
              matchingEdge->closestSegmentWithContext( sample, closest, next, nullptr, 0.0 );
              if ( next < 1 )
              {
                finish();
                continue;
              }
              const QgsPointXY start( matchingEdge->vertexAt( next - 1 ) ), end( matchingEdge->vertexAt( next ) );
              const double ux = end.x() - start.x(), uy = end.y() - start.y();
              const double edgeLength = std::hypot( ux, uy );
              if ( edgeLength == 0.0 || std::abs( ( q.x() - p.x() ) * ux + ( q.y() - p.y() ) * uy ) < 0.70 * edgeLength * p.distance( q )
                   || std::abs( ( closest.x() - sample.x() ) * ux + ( closest.y() - sample.y() ) * uy ) > 0.14 * reach * edgeLength )
              {
                finish();
                continue;
              }
            }
            if ( run.isEmpty() )
              run.append( at( static_cast<double>( k ) / count ) );
            run.append( at( static_cast<double>( k + 1 ) / count ) );
          }
        }
        finish();
      }
      return QgsGeometry::collectGeometry( parts );
    };

    const auto exact = supported( std::move( intersectionLine ) );
    if ( !exact.isEmpty() )
      return exact;
    // Coplanar fragments share a whole elevation (or parallel contours). For
    // nearly parallel fitted patches, allow sampling-scale mismatch at the seam.
    const double alignment = pa.normal[0] * pb.normal[0] + pa.normal[1] * pb.normal[1] + pa.normal[2] * pb.normal[2];
    if ( alignment < 0.89 )
      return {};
    const auto edge = supported( a.boundary.intersection( commonBoundary ).intersection( footprint ), nearlyCoplanar ? &b.boundary : nullptr );
    return edge.isEmpty() ? supported( b.boundary.intersection( commonBoundary ).intersection( footprint ), nearlyCoplanar ? &a.boundary : nullptr ) : edge;
  }

  enum class SeamKind { Uncertain, Coplanar, Smooth, Ridge, Valley, PitchBreak, PlatformEdge, Step };

  struct SurfaceContact
  {
    int first;
    int second;
    QgsGeometry trace;
    SeamKind kind;
    QgsMultiPointXY breakPoints;
    double support;
    bool separates;
    bool accepted;
    QgsGeometry measuredPlatform;
    int separationDiagnostic = -1;
  };

  class ProfilePoints
  {
    public:
      ProfilePoints( const RoofCloud &cloud, const QVector<Surface> &surfaces, const std::function<bool()> &canceled )
        : mOrigin( cloud.origin )
        , mBinSize( std::max( 0.45, 3.0 * cloud.cellSize ) )
        , mSurfaces( surfaces )
        , mCloud( cloud )
        , mBins( surfaces.size() )
      {
        for ( int i = 0; i < surfaces.size() && !canceled(); ++i )
          for ( int j = 0; j < surfaces[i].points.size(); ++j )
            mBins[i][bin( QgsPointXY( surfaces[i].points[j] ) )].append( j );
      }

      void indexCloud( const std::function<bool()> &canceled )
      {
        if ( !mCloudBins.empty() )
          return;
        for ( int i = 0; i < mCloud.samples.size() && !canceled(); ++i )
          mCloudBins[bin( QgsPointXY( mCloud.samples[i].point ) )].append( i );
      }

      template<typename Visitor>
      void visit( int surface, const QgsPointXY &center, double radius, Visitor visitor ) const
      {
        const auto first = bin( QgsPointXY( center.x() - radius, center.y() - radius ) );
        const auto last = bin( QgsPointXY( center.x() + radius, center.y() + radius ) );
        const auto &bins = surface < 0 ? mCloudBins : mBins[surface];
        for ( qint64 row = first[1]; row <= last[1]; ++row )
          for ( qint64 col = first[0]; col <= last[0]; ++col )
          {
            const auto it = bins.find( { col, row, 0 } );
            if ( it != bins.end() )
              for ( int index : it->second )
                visitor( surface < 0 ? mCloud.samples[index].point : mSurfaces[surface].points[index] );
          }
      }

    private:
      Cell bin( const QgsPointXY &point ) const
      {
        return { static_cast<qint64>( std::floor( ( point.x() - mOrigin.x() ) / mBinSize ) ),
                 static_cast<qint64>( std::floor( ( point.y() - mOrigin.y() ) / mBinSize ) ), 0 };
      }

      QgsPointXY mOrigin;
      double mBinSize;
      const QVector<Surface> &mSurfaces;
      const RoofCloud &mCloud;
      using Bins = std::unordered_map<Cell, QVector<int>, CellHash>;
      QVector<Bins> mBins;
      Bins mCloudBins;
  };

  struct SeamProfile
  {
    double slope;
    double nearSlope;
    double farSlope;
    double seamHeight;
    double firstDistance;
    int support;
  };

  std::array<std::optional<SeamProfile>, 2> seamProfiles( int index, double alongSlope, double referenceHeight,
                                                       const ProfilePoints &points, const FittedLine &seam, double cellSize,
                                                       int minimumBins = 4, double normalSlope = 0.0 )
  {
    constexpr int binCount = 6;
    const double step = std::max( 0.16, cellSize );
    const double halfWidth = std::max( 0.20, 1.1 * cellSize );
    const double offset = 0.38 * cellSize;
    struct Bin
    {
      double distance = 0.0;
      double height = 0.0;
      int count = 0;
    };
    std::array<std::array<Bin, binCount>, 2> profiles{};
    points.visit( index, seam.center, std::hypot( halfWidth, offset + binCount * step ), [&]( const QgsPoint &point ) {
      const double dx = point.x() - seam.center.x(), dy = point.y() - seam.center.y();
      const double along = dx * seam.x + dy * seam.y;
      const double across = -dx * seam.y + dy * seam.x;
      const double distance = std::abs( across );
      if ( std::abs( along ) > halfWidth || distance < offset || distance >= offset + binCount * step )
        return;
      Bin &bin = profiles[across < 0.0][static_cast<int>( ( distance - offset ) / step )];
      bin.distance += distance;
      bin.height += point.z() - referenceHeight - alongSlope * along;
      ++bin.count;
    } );

    std::array<std::optional<SeamProfile>, 2> result;
    for ( int side = 0; side < 2; ++side )
    {
      QVector<QgsPointXY> means;
      for ( const auto &bin : profiles[side] )
        if ( bin.count )
          means.append( QgsPointXY( bin.distance / bin.count, bin.height / bin.count ) );
      if ( means.size() < minimumBins || means.first().x() > 2.4 * step )
        continue;
      if ( means.size() == 1 )
      {
        const double outward = side == 0 ? normalSlope : -normalSlope;
        result[side] = SeamProfile{ outward, outward, outward, referenceHeight + means.first().y() - outward * means.first().x(),
                                    means.first().x(), 1 };
        continue;
      }
      if ( means.last().x() - means.first().x() < ( minimumBins == 4 ? 2.6 : 0.55 ) * step )
        continue;
      double sumX = 0.0, sumZ = 0.0, sumXX = 0.0, sumXZ = 0.0;
      for ( const auto &p : std::as_const( means ) )
      {
        sumX += p.x();
        sumZ += p.y();
        sumXX += p.x() * p.x();
        sumXZ += p.x() * p.y();
      }
      const double count = means.size();
      const double slope = ( sumXZ - sumX * sumZ / count ) / ( sumXX - sumX * sumX / count );
      const double intercept = ( sumZ - slope * sumX ) / count;
      const auto &middle = means[means.size() / 2];
      const auto &first = means.first(), &last = means.last();
      const double slopeNear = ( middle.y() - first.y() ) / ( middle.x() - first.x() );
      const double slopeFar = means.size() > 2 ? ( last.y() - middle.y() ) / ( last.x() - middle.x() ) : slope;
      result[side] = SeamProfile{ slope, slopeNear, slopeFar, referenceHeight + intercept, first.x(), static_cast<int>( means.size() ) };
    }
    return result;
  }

  double directionalSlope( const Plane &plane, double x, double y )
  {
    return -( plane.normal[0] * x + plane.normal[1] * y ) / plane.normal[2];
  }

  bool hasFlatInterior( const Surface &surface, double cellSize )
  {
    return surface.plane.success && surface.plane.normal[2] >= 0.9985
           && surface.plane.minorSpread >= std::max( 0.22, 1.10 * cellSize )
           && surface.plane.rmse <= std::max( 0.065, 0.35 * cellSize );
  }

  struct RoofSection
  {
    QgsPointXY center;
    QgsPointXY across;
    bool radial;
    double start;
    double step;
    QVector<double> heights;

    double position( const QgsPoint &point ) const
    {
      const double dx = point.x() - center.x(), dy = point.y() - center.y();
      return radial ? std::hypot( dx, dy ) : dx * across.x() + dy * across.y();
    }

    double height( const QgsPoint &point ) const
    {
      const double index = std::clamp( ( position( point ) - start ) / step - 0.5, -0.5, heights.size() - 0.5 );
      const int lower = std::clamp( static_cast<int>( index ), 0, static_cast<int>( heights.size() - 2 ) );
      return heights[lower] + ( index - lower ) * ( heights[lower + 1] - heights[lower] );
    }

    double localRise( const QgsPoint &point ) const
    {
      const int index = std::clamp( static_cast<int>( ( position( point ) - start ) / step ), 1, static_cast<int>( heights.size() - 2 ) );
      return 0.5 * std::abs( heights[index + 1] - heights[index - 1] );
    }
  };

  std::optional<RoofSection> measuredRoofSection( const RoofCloud &cloud, const QgsPointXY &center, const QgsPointXY &across, bool radial )
  {
    RoofSection section{ center, across, radial, 0.0, 0.0, {} };
    double start = std::numeric_limits<double>::infinity(), end = -start;
    for ( const auto &sample : cloud.samples )
    {
      const double at = section.position( sample.point );
      start = std::min( start, at );
      end = std::max( end, at );
    }
    const double span = end - start;
    if ( span < 8.0 * cloud.cellSize )
      return std::nullopt;
    const int count = std::clamp( static_cast<int>( std::ceil( span / ( 1.16 * cloud.cellSize ) ) ), 9, 52 );
    section.start = start;
    section.step = span / count;
    QVector<QVector<double>> bins( count );
    for ( const auto &sample : cloud.samples )
    {
      const int bin = std::clamp( static_cast<int>( ( section.position( sample.point ) - start ) / section.step ), 0, count - 1 );
      bins[bin].append( sample.point.z() );
    }
    for ( auto &bin : bins )
    {
      if ( bin.size() < 2 )
        return std::nullopt;
      auto median = bin.begin() + bin.size() / 2;
      std::nth_element( bin.begin(), median, bin.end() );
      section.heights.append( *median );
    }
    const auto &heights = section.heights;
    const int peak = static_cast<int>( std::max_element( heights.cbegin(), heights.cend() ) - heights.cbegin() );
    const int run = std::max( 3, count / 5 );
    if ( radial ? peak >= run : ( peak < run || peak > count - 1 - run ) )
      return std::nullopt;
    const double tolerance = std::max( 0.11, 0.70 * cloud.cellSize );
    const auto descends = [&]( int startIndex, int finish, int direction ) {
      double low = heights[startIndex];
      int rising = 0;
      for ( int i = startIndex + direction; i != finish + direction; i += direction )
      {
        rising += heights[i] > low + tolerance;
        low = std::min( low, heights[i] );
      }
      return heights[startIndex] - low > std::max( 0.35, 2.0 * tolerance ) && rising < 2;
    };
    if ( !descends( peak, count - 1, 1 ) || ( !radial && !descends( peak, 0, -1 ) ) )
      return std::nullopt;
    if ( !radial )
    {
      // A barrel steepens away from the crown along both sides. Measure the
      // near and outer thirds independently of the plane tessellation.
      const auto steepens = [&]( int sign, int width ) {
        const int inner = std::max( 2, width / 3 );
        const int outer = std::max( inner + 1, 2 * width / 3 );
        const double near = ( heights[peak] - heights[peak + sign * inner] ) / ( inner * section.step );
        const double far = ( heights[peak + sign * inner] - heights[peak + sign * outer] ) / ( ( outer - inner ) * section.step );
        return far > 1.20 * near + 0.070;
      };
      if ( !steepens( -1, peak ) || !steepens( 1, count - 1 - peak ) )
        return std::nullopt;
    }
    qsizetype agrees = 0;
    for ( const auto &sample : cloud.samples )
      agrees += std::abs( sample.point.z() - section.height( sample.point ) ) <= tolerance;
    return agrees >= 0.78 * cloud.samples.size() ? std::optional<RoofSection>( std::move( section ) ) : std::nullopt;
  }

  std::optional<RoofSection> supportedRoofSection( const RoofCloud &cloud, const QgsGeometry &footprint )
  {
    if ( footprint.isMultipart() || cloud.samples.size() < 55 )
      return std::nullopt;
    const auto center = footprint.centroid().asPoint();
    if ( auto radial = measuredRoofSection( cloud, center, {}, true ) )
      return radial;
    double area = 0.0, angle = 0.0, width = 0.0, height = 0.0;
    const auto box = footprint.orientedMinimumBoundingBox( area, angle, width, height ).asPolygon().value( 0 );
    if ( box.size() < 4 )
      return std::nullopt;
    for ( int i : { 0, 1 } )
    {
      const double x = box[i + 1].x() - box[i].x(), y = box[i + 1].y() - box[i].y();
      const double length = std::hypot( x, y );
      if ( length > 0.0 )
        if ( auto barrel = measuredRoofSection( cloud, center, QgsPointXY( x / length, y / length ), false ) )
          return barrel;
    }
    return std::nullopt;
  }

  bool hasContinuousReturns( int a, int b, const QgsPointXY &center, const Plane &pa, const Plane &pb,
                             const ProfilePoints &points, double cellSize, const RoofSection *section = nullptr )
  {
    const double reach = section ? std::max( 0.41, 2.40 * cellSize ) : std::max( 0.31, 1.85 * cellSize );
    const double reachSquared = reach * reach;
    const double clearance = std::max( 0.10, 0.57 * cellSize );
    QVector<QgsPoint> first, second;
    for ( int id : { a, b } )
      points.visit( id, center, 1.20 * reach, [&]( const QgsPoint &point ) {
        if ( center.distance( QgsPointXY( point ) ) <= 1.20 * reach )
          ( id == a ? first : second ).append( point );
      } );
    for ( const auto &p : std::as_const( first ) )
      for ( const auto &q : std::as_const( second ) )
      {
        const double x = q.x() - p.x(), y = q.y() - p.y();
        if ( x * x + y * y > reachSquared )
          continue;
        const double dz = q.z() - p.z();
        const double expected = section ? section->height( q ) - section->height( p )
                                        : 0.5 * ( directionalSlope( pa, x, y ) + directionalSlope( pb, x, y ) );
        const double variation = section ? 0.35 * std::max( section->localRise( p ), section->localRise( q ) ) : 0.0;
        if ( std::abs( dz - expected ) <= clearance + variation )
          return true;
      }
    return false;
  }

  QgsGeometry sampledPlatformSeam( const QgsGeometry &trace, const Plane &pa, const Plane &pb, bool firstFlat,
                                   const ProfilePoints &points, double cellSize, double heightTolerance,
                                   const std::function<bool()> &canceled )
  {
    int votes = 0, sections = 0;
    QVector<QgsGeometry> seams;
    for ( const auto &line : trace.asGeometryCollection() )
    {
      const double run = line.length(), spacing = std::max( 0.29, 1.35 * cellSize );
      if ( run < 2.0 * spacing )
        continue;
      const int count = std::max( 3, static_cast<int>( std::ceil( run / spacing ) ) );
      QVector<QgsPointXY> anchors;
      for ( int i = 0; i < count; ++i )
      {
        if ( canceled() )
          return {};
        const double at = ( i + 0.5 ) * run / count;
        const auto center = line.interpolate( at ).asPoint();
        const auto p = line.interpolate( std::max( 0.0, at - spacing ) ).asPoint();
        const auto q = line.interpolate( std::min( run, at + spacing ) ).asPoint();
        const double span = p.distance( q );
        if ( span <= 0.0 )
          continue;
        ++sections;
        const double x = ( q.x() - p.x() ) / span, y = ( q.y() - p.y() ) / span;
        const Plane &slope = firstFlat ? pb : pa;
        const double expected = directionalSlope( slope, -y, x );
        if ( std::abs( expected ) < 0.075 )
          continue;
        std::optional<QgsPointXY> best;
        double error = std::numeric_limits<double>::infinity();
        const Plane &platform = firstFlat ? pa : pb;
        const double flatSlope = directionalSlope( platform, -y, x );
        const double search = std::clamp( ( heightTolerance + 3.0 * platform.rmse ) / std::max( 0.08, std::abs( expected - flatSlope ) ),
                                          1.70 * cellSize, 3.80 );
        const int offsets = std::max( 1, static_cast<int>( std::ceil( search / ( 0.5 * cellSize ) ) ) );
        for ( int k = -offsets; k <= offsets; ++k )
        {
          const double offset = k * search / offsets;
          const QgsPointXY shifted( center.x() - y * offset, center.y() + x * offset );
          const FittedLine axis{ shifted, x, y };
          const double alongSlope = 0.5 * ( directionalSlope( pa, x, y ) + directionalSlope( pb, x, y ) );
          const auto profile = seamProfiles( -1, alongSlope, heightAt( slope, shifted ), points, axis, cellSize, 3 );
          if ( !profile[0] || !profile[1] )
            continue;
          for ( int side : { 0, 1 } )
          {
            const auto &ramp = *profile[side], &flat = *profile[1 - side];
            const double rampSlope = side == 0 ? expected : -expected;
            if ( std::abs( flat.slope ) > 0.049 || std::abs( flat.farSlope - flat.nearSlope ) > 0.085
                 || std::abs( ramp.nearSlope - rampSlope ) > std::max( 0.065, 0.40 * std::abs( rampSlope ) )
                 || ramp.nearSlope * rampSlope <= 0.0 || std::abs( ramp.nearSlope ) < 0.073
                 || std::abs( flat.seamHeight - ramp.seamHeight ) > heightTolerance )
              continue;
            const double residual = std::abs( flat.seamHeight - ramp.seamHeight ) + 0.8 * std::abs( flat.slope )
                                    + 0.5 * std::abs( ramp.nearSlope - rampSlope );
            if ( residual < error )
            {
              error = residual;
              best = shifted;
            }
          }
        }
        if ( best )
          anchors.append( *best );
      }
      if ( anchors.size() < 3 || anchors.first().distance( anchors.last() ) < 0.58 * run )
        continue;
      const auto path = line.asPolyline();
      const double span = path.first().distance( path.last() );
      if ( span < 0.93 * run )
        continue;
      const FittedLine axis{ path.first(), ( path.last().x() - path.first().x() ) / span, ( path.last().y() - path.first().y() ) / span };
      QVector<double> offsets;
      for ( const auto &anchor : std::as_const( anchors ) )
        offsets.append( -axis.y * ( anchor.x() - axis.center.x() ) + axis.x * ( anchor.y() - axis.center.y() ) );
      auto median = offsets.begin() + offsets.size() / 2;
      std::nth_element( offsets.begin(), median, offsets.end() );
      const double tolerance = std::max( 0.35, 1.7 * cellSize );
      const auto consistent = std::count_if( offsets.cbegin(), offsets.cend(), [&]( double offset ) { return std::abs( offset - *median ) <= tolerance; } );
      if ( consistent < 0.72 * anchors.size() )
        continue;
      const FittedLine boundary{ QgsPointXY( axis.center.x() - axis.y * *median, axis.center.y() + axis.x * *median ), axis.x, axis.y };
      seams.append( QgsGeometry::fromPolylineXY( { boundary.center, pointOnLine( boundary, span ) } ) );
      votes += consistent;
    }
    return votes >= 3 && votes >= 0.54 * sections ? QgsGeometry::collectGeometry( seams ) : QgsGeometry();
  }

  SurfaceContact classifyContact( int a, int b, QgsGeometry trace, const QVector<Surface> &surfaces,
                                  ProfilePoints &points, double cellSize, double heightTolerance, const std::function<bool()> &canceled )
  {
    SurfaceContact contact{ a, b, std::move( trace ), SeamKind::Uncertain, {}, 0.0, false, false, {} };
    const auto &pa = surfaces[a].plane, &pb = surfaces[b].plane;
    const double gradientChange = std::hypot( directionalSlope( pa, 1.0, 0.0 ) - directionalSlope( pb, 1.0, 0.0 ),
                                              directionalSlope( pa, 0.0, 1.0 ) - directionalSlope( pb, 0.0, 1.0 ) );
    const bool firstFlat = hasFlatInterior( surfaces[a], cellSize ), secondFlat = hasFlatInterior( surfaces[b], cellSize );
    const double spacing = std::max( 0.18, 0.94 * cellSize );
    const double maximumMeasuredGap = std::max( 0.37, 2.85 * cellSize );
    const double measuredHeightTolerance = std::max( 0.11, 0.83 * heightTolerance );
    double length = 0.0, joined = 0.0, ridges = 0.0, valleys = 0.0, platforms = 0.0, steps = 0.0, breaks = 0.0;
    int supported = 0, ridgeSections = 0, platformSections = 0, stepSections = 0;
    QgsMultiPointXY breakPoints;
    for ( const auto &line : contact.trace.asGeometryCollection() )
    {
      const double run = line.length();
      if ( run < 0.95 * spacing )
        continue;
      const int samples = std::max( 2, static_cast<int>( std::ceil( run / spacing ) ) );
      const double weight = run / samples;
      length += run;
      for ( int i = 0; i < samples; ++i )
      {
        const double at = ( i + 0.5 ) * weight;
        const QgsPointXY center = line.interpolate( at ).asPoint();
        const QgsPointXY before = line.interpolate( std::max( 0.0, at - spacing ) ).asPoint();
        const QgsPointXY after = line.interpolate( std::min( run, at + spacing ) ).asPoint();
        const double span = before.distance( after );
        if ( span <= 0.0 )
          continue;
        const FittedLine axis{ center, ( after.x() - before.x() ) / span, ( after.y() - before.y() ) / span };
        const auto profile = [&]( int id, const Plane &plane ) {
          return seamProfiles( id, directionalSlope( plane, axis.x, axis.y ), heightAt( plane, center ), points, axis, cellSize,
                               1, directionalSlope( plane, -axis.y, axis.x ) );
        };
        const auto ax = profile( a, pa ), bx = profile( b, pb );
        int side = 0;
        if ( ax[1] && bx[0] && ( !ax[0] || !bx[1] || ax[1]->support + bx[0]->support > ax[0]->support + bx[1]->support ) )
          side = 1;
        if ( !ax[side] || !bx[1 - side] )
          continue;
        const auto &left = *ax[side], &right = *bx[1 - side];
        if ( left.firstDistance + right.firstDistance > maximumMeasuredGap )
          continue;
        const double mismatch = std::abs( left.seamHeight - right.seamHeight );
        const double sign = side == 0 ? 1.0 : -1.0;
        const double expectedA = directionalSlope( pa, -sign * axis.y, sign * axis.x );
        const double expectedB = directionalSlope( pb, sign * axis.y, -sign * axis.x );
        const bool measuredSlopes = std::min( left.support, right.support ) >= 2;
        const bool wideProfiles = std::min( left.support, right.support ) >= 3;
        const double turn = std::abs( left.slope + right.slope );
        const double nearTurn = std::abs( left.nearSlope + right.nearSlope );
        const bool sharp = nearTurn >= 0.76 * turn;
        const auto &flat = firstFlat ? left : right;
        const auto &slope = firstFlat ? right : left;
        const double expectedSlope = firstFlat ? expectedB : expectedA;
        if ( firstFlat != secondFlat && wideProfiles && sharp && mismatch <= measuredHeightTolerance
             && std::abs( flat.slope ) <= 0.07 && std::abs( flat.nearSlope - flat.farSlope ) <= 0.095
             && std::abs( slope.nearSlope ) >= 0.075 && std::abs( expectedSlope ) >= 0.075
             && slope.slope * expectedSlope > 0.0 && turn >= 0.095 )
        {
          platforms += weight;
          ++platformSections;
        }
        if ( mismatch > measuredHeightTolerance )
        {
          if ( wideProfiles && mismatch >= std::max( 0.21, 1.60 * measuredHeightTolerance ) )
          {
            steps += weight;
            ++stepSections;
          }
          continue;
        }
        // A fitted plane alone may supply the slope in a narrow strip. The fit
        // must still have returns close to the seam on opposite sides.
        if ( !measuredSlopes && gradientChange > 0.65 && std::min( std::abs( expectedA ), std::abs( expectedB ) ) < 0.08 )
          continue;
        ++supported;
        const bool definiteRidge = wideProfiles && sharp && left.nearSlope < -0.047 && right.nearSlope < -0.047
                                   && expectedA < -0.045 && expectedB < -0.045;
        const bool definiteValley = wideProfiles && sharp && left.nearSlope > 0.047 && right.nearSlope > 0.047
                                    && expectedA > 0.045 && expectedB > 0.045;
        if ( definiteRidge )
        {
          ridges += weight;
          ++ridgeSections;
        }
        else if ( definiteValley )
          valleys += weight;
        else if ( measuredSlopes && sharp && nearTurn >= 0.28 && turn >= 0.32 && left.slope * right.slope < -0.04 )
        {
          breaks += weight;
          breakPoints.append( center );
        }
        else if ( gradientChange <= 0.24 || turn <= 0.24 || !sharp )
          joined += weight;
      }
    }
    if ( length <= 0.0 )
      return contact;
    const bool strongPlatform = platformSections >= 3 && platforms >= 0.48 * length;
    if ( !strongPlatform && firstFlat != secondFlat && gradientChange >= 0.080 && length >= std::max( 0.88, 3.25 * cellSize ) )
    {
      points.indexCloud( canceled );
      if ( !canceled() )
        contact.measuredPlatform = sampledPlatformSeam( contact.trace, pa, pb, firstFlat, points, cellSize, measuredHeightTolerance, canceled );
    }
    if ( strongPlatform || !contact.measuredPlatform.isEmpty() )
    {
      contact.kind = SeamKind::PlatformEdge;
      contact.separates = true;
    }
    else if ( stepSections >= 3 && steps >= 0.57 * length )
    {
      contact.kind = SeamKind::Step;
      contact.separates = true;
    }
    else if ( ridgeSections >= 2 && ridges >= 0.40 * length )
    {
      contact.kind = SeamKind::Ridge;
      contact.support = ridges;
    }
    else if ( valleys >= 0.43 * length )
    {
      contact.kind = SeamKind::Valley;
      contact.support = valleys;
    }
    else if ( breakPoints.size() >= 2 && breaks >= 0.44 * length )
    {
      contact.kind = SeamKind::PitchBreak;
      contact.breakPoints = std::move( breakPoints );
      contact.support = breaks;
    }
    else if ( supported >= 2 && joined >= 0.50 * length )
    {
      contact.kind = gradientChange < 0.095 ? SeamKind::Coplanar : SeamKind::Smooth;
      contact.support = joined;
    }
    if ( contact.kind == SeamKind::Uncertain )
    {
      const double alignment = pa.normal[0] * pb.normal[0] + pa.normal[1] * pb.normal[1] + pa.normal[2] * pb.normal[2];
      if ( alignment >= 0.855 && ( firstFlat == secondFlat || gradientChange <= 0.16 ) )
      {
        int links = 0;
        double measured = 0.0;
        for ( const auto &part : contact.trace.asGeometryCollection() )
        {
          const double run = part.length();
          if ( run <= 0.0 )
            continue;
          const int count = std::max( 2, static_cast<int>( std::ceil( run / spacing ) ) );
          for ( int i = 0; i < count; ++i )
          {
            const auto center = part.interpolate( ( i + 0.5 ) * run / count ).asPoint();
            if ( hasContinuousReturns( a, b, center, pa, pb, points, cellSize ) )
            {
              ++links;
              measured += run / count;
            }
          }
        }
        if ( links >= 2 && measured >= 0.55 * length )
        {
          contact.kind = gradientChange < 0.095 ? SeamKind::Coplanar : SeamKind::Smooth;
          contact.support = 0.75 * measured;
        }
      }
    }
    return contact;
  }

  struct MeasuredRidge
  {
    QgsPoint first;
    QgsPoint last;
  };

  QVector<MeasuredRidge> ridgeRuns( const SurfaceContact &contact, const QVector<Surface> &surfaces, double cellSize )
  {
    QVector<MeasuredRidge> runs;
    if ( contact.support < std::max( 0.60, 2.65 * cellSize ) )
      return runs;
    const auto &a = surfaces[contact.first].plane, &b = surfaces[contact.second].plane;
    const auto at = [&]( const QgsPointXY &p ) { return QgsPoint( p.x(), p.y(), 0.5 * ( heightAt( a, p ) + heightAt( b, p ) ) ); };
    for ( const auto &part : contact.trace.asGeometryCollection() )
    {
      const auto line = part.asPolyline();
      if ( line.size() > 1 && line.first().distance( line.last() ) >= std::max( 0.60, 2.65 * cellSize ) )
        runs.append( { at( line.first() ), at( line.last() ) } );
    }
    return runs;
  }

  bool ridgesContinue( const QVector<MeasuredRidge> &first, const QVector<MeasuredRidge> &second, double cellSize )
  {
    const double reach = std::max( 0.34, 2.25 * cellSize );
    const double heightTolerance = std::max( 0.16, 0.80 * cellSize );
    for ( const auto &a : first )
      for ( const auto &b : second )
      {
        for ( const auto *p : { &a.first, &a.last } )
          for ( const auto *q : { &b.first, &b.last } )
            if ( std::hypot( p->x() - q->x(), p->y() - q->y() ) <= reach && std::abs( p->z() - q->z() ) <= heightTolerance )
              return true;
        const double ax = a.last.x() - a.first.x(), ay = a.last.y() - a.first.y();
        const double bx = b.last.x() - b.first.x(), by = b.last.y() - b.first.y();
        const double al = std::hypot( ax, ay ), bl = std::hypot( bx, by );
        QgsPointXY junction;
        if ( !intersectLines( { QgsPointXY( a.first ), ax / al, ay / al }, { QgsPointXY( b.first ), bx / bl, by / bl }, junction ) )
          continue;
        const auto nearEnd = [&]( const MeasuredRidge &ridge ) {
          return std::min( QgsPointXY( ridge.first ).distance( junction ), QgsPointXY( ridge.last ).distance( junction ) ) <= 1.80 * reach;
        };
        if ( !nearEnd( a ) || !nearEnd( b ) )
          continue;
        const auto z = [&]( const MeasuredRidge &ridge, double dx, double dy, double length ) {
          const double t = ( ( junction.x() - ridge.first.x() ) * dx + ( junction.y() - ridge.first.y() ) * dy ) / ( length * length );
          return ridge.first.z() + t * ( ridge.last.z() - ridge.first.z() );
        };
        if ( std::abs( z( a, ax, ay, al ) - z( b, bx, by, bl ) ) <= heightTolerance )
          return true;
      }
    return false;
  }

  class SurfaceGroups
  {
    public:
      explicit SurfaceGroups( int count )
        : mParents( count )
        , mForbidden( count )
      {
        std::iota( mParents.begin(), mParents.end(), 0 );
      }

      int root( int id ) { return rootOf( mParents, id ); }

      void separate( int a, int b )
      {
        a = root( a );
        b = root( b );
        if ( a != b )
        {
          mForbidden[a].insert( b );
          mForbidden[b].insert( a );
        }
      }

      void merge( int a, int b )
      {
        a = root( a );
        b = root( b );
        if ( a == b || mForbidden[a].contains( b ) )
          return;
        mParents[b] = a;
        for ( int other : std::as_const( mForbidden[b] ) )
        {
          mForbidden[other].remove( b );
          mForbidden[other].insert( a );
          mForbidden[a].insert( other );
        }
        mForbidden[b].clear();
      }

    private:
      QVector<int> mParents;
      QVector<QSet<int>> mForbidden;
  };

  void protectEnclosedBreaks( QVector<SurfaceContact> &contacts, const QVector<Surface> &surfaces, SurfaceGroups &groups,
                             double cellSize, const std::function<bool()> &canceled )
  {
    std::map<std::pair<int, int>, QVector<int>> pairs;
    for ( int i = 0; i < contacts.size(); ++i )
    {
      const auto &contact = contacts[i];
      if ( contact.kind != SeamKind::PitchBreak )
        continue;
      const int a = groups.root( contact.first ), b = groups.root( contact.second );
      if ( a != b )
        pairs[{ std::min( a, b ), std::max( a, b ) }].append( i );
    }
    if ( pairs.empty() )
      return;
    QVector<QVector<QgsGeometry>> parts( surfaces.size() );
    for ( int i = 0; i < surfaces.size(); ++i )
      parts[groups.root( i )].append( surfaces[i].shape );
    for ( const auto &[ids, edges] : pairs )
    {
      if ( canceled() )
        return;
      QgsMultiPointXY samples;
      for ( int edge : edges )
        samples += contacts[edge].breakPoints;
      if ( samples.size() < 6 )
        continue;
      const auto a = QgsGeometry::unaryUnion( parts[ids.first] ), b = QgsGeometry::unaryUnion( parts[ids.second] );
      const auto &small = a.area() < b.area() ? a : b;
      const auto &large = a.area() < b.area() ? b : a;
      const auto ringSupport = QgsGeometry::fromMultiPointXY( samples ).convexHull();
      if ( small.area() < std::max( 0.65, 9.0 * cellSize * cellSize ) || small.area() >= 0.60 * large.area()
           || ringSupport.area() < 0.48 * small.area() || ringSupport.intersection( small ).area() < 0.40 * small.area()
           || large.convexHull().intersection( small ).area() < 0.98 * small.area() )
        continue;
      // A local change of pitch can be a fold within one roof. Only a break
      // supported around the smaller piece can separate an attached structure.
      const QgsPointXY center = small.centroid().asPoint();
      QVector<double> angles;
      for ( const auto &sample : std::as_const( samples ) )
        angles.append( std::atan2( sample.y() - center.y(), sample.x() - center.x() ) );
      std::sort( angles.begin(), angles.end() );
      double largestGap = 2.0 * M_PI - angles.last() + angles.first();
      for ( int i = 1; i < angles.size(); ++i )
        largestGap = std::max( largestGap, angles[i] - angles[i - 1] );
      if ( largestGap > 2.35 )
        continue;
      for ( int edge : edges )
        contacts[edge].separates = true;
    }
  }

  double enclosedSeamSupport( const QgsGeometry &hole, const ProfilePoints &points, double cellSize )
  {
    const auto ring = hole.simplify( 0.45 * cellSize ).asPolygon().value( 0 );
    if ( ring.size() < 5 )
      return 0.0;
    const auto line = QgsGeometry::fromPolylineXY( ring );
    const double length = line.length();
    const double spacing = std::max( 0.29, 1.35 * cellSize );
    const int sections = std::max( 8, static_cast<int>( std::ceil( length / spacing ) ) );
    const auto at = [&]( double distance ) { return line.interpolate( std::fmod( distance + length, length ) ).asPoint(); };
    int votes = 0;
    std::array<bool, 4> quarters{};
    for ( int i = 0; i < sections; ++i )
    {
      const double position = i * length / sections;
      const auto center = at( position );
      const auto before = at( position - spacing ), after = at( position + spacing );
      const double span = before.distance( after );
      if ( span <= 0.0 )
        continue;
      const double x = ( after.x() - before.x() ) / span, y = ( after.y() - before.y() ) / span;
      for ( double offset : { 0.0, -0.72 * cellSize, 0.72 * cellSize } )
      {
        const FittedLine axis{ QgsPointXY( center.x() - offset * y, center.y() + offset * x ), x, y };
        const auto profile = seamProfiles( -1, 0.0, 0.0, points, axis, cellSize );
        if ( !profile[0] || !profile[1] )
          continue;
        const auto &a = *profile[0], &b = *profile[1];
        const double kink = std::abs( a.slope + b.slope );
        const double nearKink = std::abs( a.nearSlope + b.nearSlope );
        if ( a.slope * b.slope >= -0.04 || kink < 0.32 || nearKink < std::max( 0.28, 0.80 * kink )
             || std::abs( a.seamHeight - b.seamHeight ) > std::max( 0.15, 0.80 * cellSize ) )
          continue;
        ++votes;
        quarters[4 * i / sections] = true;
        break;
      }
    }
    if ( votes < 0.60 * sections || !std::all_of( quarters.begin(), quarters.end(), []( bool supported ) { return supported; } ) )
      return 0.0;
    return static_cast<double>( votes ) / sections;
  }

  bool samplesMeet( const SurfaceGroup &a, const SurfaceGroup &b, const QVector<Surface> &surfaces,
                    const ProfilePoints &points, double cellSize )
  {
    const double reach = std::max( 0.22, 1.50 * cellSize );
    const double clearance = std::max( 0.10, 0.48 * cellSize );
    for ( int i : a.members )
      for ( int j : b.members )
      {
        if ( !surfaces[i].shape.boundingBox().buffered( reach ).intersects( surfaces[j].shape.boundingBox() ) )
          continue;
        int close = 0;
        for ( const auto &p : surfaces[i].points )
        {
          bool connected = false;
          points.visit( j, QgsPointXY( p ), reach, [&]( const QgsPoint &q ) {
            const double distance = std::hypot( p.x() - q.x(), p.y() - q.y() );
            connected |= distance <= reach && std::abs( p.z() - q.z() ) <= clearance + 1.10 * distance;
          } );
          if ( connected && ++close >= 5 )
            return true;
        }
      }
    return false;
  }

  void recoverEnclosedRoofs( QVector<SurfaceGroup> &groups, const QVector<Surface> &surfaces, ProfilePoints &points, double cellSize,
                            const std::function<bool()> &canceled, RoofRegions::Diagnostics *diagnostics )
  {
    for ( auto &outer : groups )
    {
      for ( const auto &part : polygons( outer.shape ) )
      {
        const auto rings = part.asPolygon();
        for ( int i = 1; i < rings.size(); ++i )
        {
          if ( canceled() )
            return;
          const auto hole = QgsGeometry::fromPolygonXY( { rings[i] } );
          if ( hole.area() < std::max( 0.65, 12.0 * cellSize * cellSize ) )
            continue;
          QVector<int> inside;
          for ( int j = 0; j < groups.size(); ++j )
          {
            const auto &inner = groups[j];
            if ( &inner != &outer && !inner.shape.isEmpty() && !outer.neighbors.contains( inner.id )
                 && hole.boundingBox().intersects( inner.shape.boundingBox() )
                 && hole.intersection( inner.shape ).area() >= 0.79 * inner.shape.area() )
              inside.append( j );
          }
          if ( inside.isEmpty() )
            continue;
          points.indexCloud( canceled );
          if ( canceled() )
            return;
          if ( enclosedSeamSupport( hole, points, cellSize ) == 0.0 )
            continue;

          // Start where the measured rim meets the inner roof and recover its
          // remaining RANSAC fragments by following nearby 3D returns inward.
          const auto rim = QgsGeometry( hole.constGet()->boundary() );
          const auto seed = std::max_element( inside.cbegin(), inside.cend(), [&]( int a, int b ) {
            return groups[a].shape.intersection( hole ).area() < groups[b].shape.intersection( hole ).area();
          } );
          QVector<int> connected{ *seed };
          QSet<int> protectedGroups = groups[*seed].neighbors;
          for ( int k = 0; k < connected.size(); ++k )
            for ( int j : std::as_const( inside ) )
            {
              if ( connected.contains( j ) || protectedGroups.contains( groups[j].id )
                   || !samplesMeet( groups[connected[k]], groups[j], surfaces, points, cellSize ) )
                continue;
              connected.append( j );
              protectedGroups.unite( groups[j].neighbors );
            }
          QVector<QgsGeometry> measured;
          for ( int j : std::as_const( connected ) )
            measured.append( groups[j].shape );
          const auto support = QgsGeometry::unaryUnion( measured ).intersection( hole );
          if ( support.area() < 0.70 * hole.area() || support.distance( rim ) > cellSize )
            continue;

          auto &merged = groups[*seed];
          for ( int j : std::as_const( connected ) )
            if ( j != *seed )
            {
              merged.members += groups[j].members;
              for ( auto &neighbor : groups )
                if ( neighbor.neighbors.remove( groups[j].id ) )
                  neighbor.neighbors.insert( merged.id );
              groups[j].shape = {};
            }
          merged.neighbors = std::move( protectedGroups );
          merged.neighbors.insert( outer.id );
          outer.neighbors.insert( merged.id );
          merged.shape = hole;
          merged.envelope = hole;
          if ( diagnostics )
            diagnostics->separateConnections.append( rim );
        }
      }
    }
    groups.erase( std::remove_if( groups.begin(), groups.end(), []( const auto &group ) { return group.shape.isEmpty(); } ), groups.end() );
  }

  void splitClosedSeams( QVector<SurfaceGroup> &groups, const QVector<Surface> &surfaces, const RoofCloud &cloud,
                         ProfilePoints &profiles, const std::function<bool()> &canceled, RoofRegions::Diagnostics *diagnostics )
  {
    const double cellSize = cloud.cellSize;
    const double minimumArea = std::max( 0.85, 14.0 * cellSize * cellSize );
    int nextId = surfaces.size();
    QVector<SurfaceGroup> additions;
    for ( auto &group : groups )
    {
      if ( canceled() )
        return;
      // Curved roofs may be subdivided into many RANSAC patches whose edges do
      // not follow a closed seam. Try height sections through the grouped support.
      if ( group.members.size() < 6 || group.shape.area() < 4.0 * minimumArea )
        continue;
      QVector<QgsPoint> points;
      for ( int member : std::as_const( group.members ) )
        points += surfaces[member].points;
      std::sort( points.begin(), points.end(), []( const auto &a, const auto &b ) { return a.z() < b.z(); } );
      const QgsGeometry domain = group.shape.removeInteriorRings( 0.65 * minimumArea );
      const QgsGeometry boundary( domain.constGet()->boundary() );
      QgsGeometry island;
      double best = 0.0, previousLevel = -std::numeric_limits<double>::infinity();
      for ( double percentile : { 0.60, 0.69, 0.76, 0.82, 0.86, 0.89, 0.92, 0.95, 0.97 } )
      {
        if ( canceled() )
          return;
        const int first = percentile * points.size();
        const double level = points[first].z();
        if ( level - previousLevel < std::max( 0.06, 0.33 * cellSize ) )
          continue;
        previousLevel = level;
        const auto upper = outline( cloud, points.mid( first ) ).intersection( domain );
        for ( const auto &area : polygons( upper ) )
        {
          if ( area.area() < minimumArea || area.area() > 0.42 * group.shape.area()
               || area.distance( boundary ) < std::max( 0.22, 1.4 * cellSize ) )
            continue;
          profiles.indexCloud( canceled );
          if ( canceled() )
            return;
          const auto candidate = area.removeInteriorRings();
          if ( candidate.difference( domain ).area() > 1e-6 )
            continue;
          const double score = enclosedSeamSupport( candidate, profiles, cellSize );
          if ( score > best )
          {
            best = score;
            island = candidate;
          }
        }
      }
      if ( island.isEmpty() )
        continue;
      const QgsGeometry base = domain.difference( island );
      if ( polygons( base ).size() != 1 || !base.isGeosValid() )
        continue;
      const int id = nextId++;
      additions.append( { id, { group.id }, group.members, island, island, false, true } );
      group.neighbors.insert( id );
      group.shape = base;
      group.resample = true;
      if ( diagnostics )
      {
        const QgsGeometry seam( island.constGet()->boundary() );
        const auto corridor = seam.buffer( 0.8 * cellSize, 4 );
        for ( auto &trace : diagnostics->contourConnections )
          if ( trace.boundingBox().intersects( corridor.boundingBox() ) )
            trace = trace.difference( corridor );
        diagnostics->contourConnections.erase( std::remove_if( diagnostics->contourConnections.begin(), diagnostics->contourConnections.end(),
                                                               []( const auto &trace ) { return trace.isEmpty(); } ),
                                               diagnostics->contourConnections.end() );
        diagnostics->separateConnections.append( seam );
      }
    }
    groups += additions;
  }

  void fitOpenPlatformBoundary( QVector<SurfaceGroup> &groups, const QVector<SurfaceContact> &contacts,
                                SurfaceGroups &grouping, const QgsGeometry &footprint )
  {
    if ( groups.size() != 2 || footprint.isMultipart()
         || std::none_of( contacts.cbegin(), contacts.cend(), []( const auto &contact ) { return !contact.measuredPlatform.isEmpty(); } ) )
      return;
    auto &first = groups[0], &second = groups[1];
    const auto domain = first.shape.combine( second.shape );
    if ( polygons( domain ).size() != 1 || domain.area() < 0.88 * footprint.area() )
      return;
    const auto bounds = domain.boundingBox();
    const double extent = 2.0 * std::hypot( bounds.width(), bounds.height() );
    for ( const auto &contact : contacts )
    {
      if ( contact.measuredPlatform.isEmpty() || grouping.root( contact.first ) == grouping.root( contact.second ) )
        continue;
      const auto segments = contact.measuredPlatform.asGeometryCollection();
      for ( const auto &part : segments )
      {
        const auto points = part.asPolyline();
        if ( points.size() < 2 )
          continue;
        const auto &p = points.first(), &q = points.last();
        const double length = p.distance( q );
        if ( length <= 0.0 )
          continue;
        const FittedLine seam{ p, ( q.x() - p.x() ) / length, ( q.y() - p.y() ) / length };
        const auto across = [&]( const QgsPointXY &point ) {
          return -seam.y * ( point.x() - p.x() ) + seam.x * ( point.y() - p.y() );
        };
        const double a = across( first.shape.centroid().asPoint() ), b = across( second.shape.centroid().asPoint() );
        if ( a * b >= 0.0 )
          continue;
        const auto start = pointOnLine( seam, -extent ), end = pointOnLine( seam, extent );
        const auto fullSeam = QgsGeometry::fromPolylineXY( { start, end } ).intersection( domain );
        QVector<QPair<double, double>> spans;
        for ( const auto &segment : segments )
        {
          const auto vertices = segment.asPolyline();
          if ( vertices.size() < 2 || std::abs( across( vertices.first() ) ) > 0.18 || std::abs( across( vertices.last() ) ) > 0.18 )
            continue;
          const double from = linePosition( seam, vertices.first() ), to = linePosition( seam, vertices.last() );
          spans.append( { std::min( from, to ), std::max( from, to ) } );
        }
        std::sort( spans.begin(), spans.end() );
        double measured = 0.0, previous = -extent;
        for ( const auto &[from, to] : std::as_const( spans ) )
        {
          measured += std::max( 0.0, to - std::max( from, previous ) );
          previous = std::max( previous, to );
        }
        if ( measured < 0.78 * fullSeam.length() )
          continue;
        const double dx = ( a > 0.0 ? -seam.y : seam.y ) * extent, dy = ( a > 0.0 ? seam.x : -seam.x ) * extent;
        const auto clip = QgsGeometry::fromPolygonXY( { { start, end, QgsPointXY( end.x() + dx, end.y() + dy ),
                                                            QgsPointXY( start.x() + dx, start.y() + dy ), start } } );
        const auto shapeA = domain.intersection( clip ), shapeB = domain.difference( clip );
        if ( polygons( shapeA ).size() != 1 || polygons( shapeB ).size() != 1 || !shapeA.isGeosValid() || !shapeB.isGeosValid()
             || shapeA.intersection( first.shape ).area() < 0.58 * first.shape.area()
             || shapeB.intersection( second.shape ).area() < 0.58 * second.shape.area() )
          continue;
        const auto members = first.members + second.members;
        first.shape = shapeA;
        second.shape = shapeB;
        for ( auto &group : groups )
        {
          group.envelope = group.shape.removeInteriorRings();
          group.members = members;
          group.resample = true;
        }
        return;
      }
    }
  }

  void identifyFrustums( QVector<SurfaceGroup> &groups, const QVector<SurfaceContact> &contacts, const QVector<Surface> &surfaces,
                         SurfaceGroups &grouping, double cellSize, const std::function<bool()> &canceled )
  {
    struct SlopeSeam
    {
      int group;
      int surface;
      QgsGeometry trace;
      int diagnostic;
    };
    const double reach = std::max( 0.30, 2.25 * cellSize );
    const double spacing = std::max( 0.24, 1.1 * cellSize );
    for ( auto &top : groups )
    {
      if ( canceled() )
        return;
      if ( top.frustumTop >= 0 || !hasUsableSize( top.shape, cellSize ) )
        continue;
      const auto outline = top.shape.removeInteriorRings( 4.0 * cellSize * cellSize ).simplify( 0.65 * cellSize ).asPolygon();
      if ( outline.size() != 1 )
        continue;

      QVector<SlopeSeam> seams;
      for ( const auto &contact : contacts )
      {
        if ( contact.kind != SeamKind::PlatformEdge )
          continue;
        const int first = grouping.root( contact.first ), second = grouping.root( contact.second );
        if ( first == second || ( first != top.id && second != top.id ) )
          continue;
        const int upper = first == top.id ? contact.first : contact.second;
        const int lower = first == top.id ? contact.second : contact.first;
        if ( hasFlatInterior( surfaces[upper], cellSize ) && !hasFlatInterior( surfaces[lower], cellSize ) )
          seams.append( { grouping.root( lower ), lower, contact.measuredPlatform.isEmpty() ? contact.trace : contact.measuredPlatform,
                          contact.separationDiagnostic } );
      }
      if ( seams.size() < 3 )
        continue;
      QVector<QgsPoint> topPoints;
      for ( int member : std::as_const( top.members ) )
        topPoints += surfaces[member].points;
      const auto plateau = BuildingRoof::fitLocalRoofPlane( topPoints );
      if ( !plateau.success || plateau.normal[2] < 0.9985 || plateau.rmse > std::max( 0.075, 0.43 * cellSize ) )
        continue;

      QVector<double> directions;
      QSet<int> sideGroups, supportedFaces;
      double total = 0.0, supported = 0.0;
      for ( const auto &edge : ringEdges( withoutCollinearCorners( outline.first() ) ) )
      {
        if ( edge.length < 0.65 * spacing )
          continue;
        total += edge.length;
        const int samples = std::max( 1, static_cast<int>( std::ceil( edge.length / spacing ) ) );
        const double step = edge.length / samples;
        const double x = edge.outside * edge.line.y, y = -edge.outside * edge.line.x;
        int confirmed = 0;
        for ( int i = 0; i < samples; ++i )
        {
          const QgsPointXY xy = pointOnLine( edge.line, ( i + 0.5 ) * step );
          const auto at = QgsGeometry::fromPointXY( xy );
          const double z = heightAt( plateau, xy );
          for ( const auto &seam : std::as_const( seams ) )
          {
            const auto &slope = surfaces[seam.surface];
            const double grade = directionalSlope( slope.plane, x, y );
            if ( grade > -0.075 || !seam.trace.boundingBox().buffered( reach ).intersects( at.boundingBox() )
                 || seam.trace.distance( at ) > reach || slope.shape.distance( at ) > reach
                 || std::abs( heightAt( slope.plane, xy ) - z ) > std::max( 0.14, 0.60 * cellSize ) - 0.85 * reach * grade )
              continue;
            ++confirmed;
            sideGroups.insert( seam.group );
            supportedFaces.insert( seam.surface );
            break;
          }
        }
        supported += confirmed * step;
        if ( confirmed > 0 && confirmed >= 0.54 * samples )
          directions.append( std::atan2( y, x ) );
      }
      if ( directions.size() < 3 || supported < 0.72 * total )
        continue;
      std::sort( directions.begin(), directions.end() );
      double largestGap = 2.0 * M_PI - directions.last() + directions.first();
      for ( int i = 1; i < directions.size(); ++i )
        largestGap = std::max( largestGap, directions[i] - directions[i - 1] );
      if ( largestGap > 2.40 )
        continue;

      QVector<QgsGeometry> parts{ top.shape };
      QVector<SurfaceGroup *> sides;
      bool otherRoof = false;
      for ( auto &group : groups )
      {
        if ( !sideGroups.contains( group.id ) )
          continue;
        if ( group.frustumTop >= 0 || !group.frustumOutline.isEmpty() )
        {
          otherRoof = true;
          break;
        }
        double totalArea = 0.0, joinedArea = 0.0;
        for ( int member : std::as_const( group.members ) )
        {
          const double area = surfaces[member].shape.area();
          totalArea += area;
          if ( supportedFaces.contains( member ) )
            joinedArea += area;
        }
        if ( joinedArea < 0.73 * totalArea )
        {
          otherRoof = true;
          break;
        }
        sides.append( &group );
        parts.append( group.shape );
      }
      if ( otherRoof || sides.isEmpty() )
        continue;
      const auto combined = QgsGeometry::unaryUnion( parts ).buffer( 0.66 * cellSize, 4 ).buffer( -0.66 * cellSize, 4 );
      if ( polygons( combined ).size() != 1 || combined.area() < 1.12 * top.shape.area() )
        continue;
      top.frustumOutline = combined;
      for ( const auto &seam : std::as_const( seams ) )
        if ( sideGroups.contains( seam.group ) && seam.diagnostic >= 0 )
          top.frustumSeams.insert( seam.diagnostic );
      for ( auto *side : std::as_const( sides ) )
        side->frustumTop = top.id;
    }
  }

  QVector<SurfaceGroup> groupSurfacePlanes( const QVector<Surface> &surfaces, const QgsGeometry &footprint, const RoofCloud &cloud,
                                            const std::function<bool()> &canceled, RoofRegions::Diagnostics *diagnostics )
  {
    const double cellSize = cloud.cellSize;
    const double reach = std::max( 0.22, 2.15 * cellSize );
    const double heightTolerance = std::max( 0.14, 0.78 * cellSize );
    ProfilePoints points( cloud, surfaces, canceled );
    // Orthogonal RANSAC can describe a curve with only a few wide facets.
    const auto section = surfaces.size() >= 3 ? supportedRoofSection( cloud, footprint ) : std::nullopt;
    QVector<bool> followsSection( surfaces.size(), false );
    if ( section )
    {
      const double tolerance = std::max( 0.13, 0.92 * cellSize );
      for ( int i = 0; i < surfaces.size(); ++i )
      {
        if ( canceled() )
          return {};
        const auto &samples = surfaces[i].points;
        const auto agrees = std::count_if( samples.cbegin(), samples.cend(), [&]( const auto &sample ) {
          return std::abs( sample.z() - section->height( sample ) ) <= tolerance + 0.40 * section->localRise( sample );
        } );
        followsSection[i] = agrees >= 0.55 * samples.size();
      }
    }
    QVector<SurfaceContact> contacts;
    for ( int i = 0; i < surfaces.size(); ++i )
      for ( int j = 0; j < i; ++j )
      {
        if ( canceled() )
          return {};
        if ( surfaces[i].planeId == surfaces[j].planeId )
          continue;
        auto seam = sharedContour( surfaces[i], surfaces[j], footprint, reach, heightTolerance );
        const bool commonSection = section && followsSection[i] && followsSection[j]
                                   && surfaces[i].shape.boundingBox().buffered( reach ).intersects( surfaces[j].shape.boundingBox() );
        SurfaceContact contact{ i, j, {}, SeamKind::Uncertain, {}, 0.0, false, false, {} };
        if ( !seam.isEmpty() )
          contact = classifyContact( i, j, std::move( seam ), surfaces, points, cellSize, heightTolerance, canceled );

        // Neighboring tangent fits to a measured curve can intersect beyond
        // their face extents. Follow measured returns along the nearby edges.
        if ( commonSection && !contact.separates )
        {
          auto boundary = contact.trace;
          if ( boundary.isEmpty() )
            boundary = surfaces[i].boundary.intersection( surfaces[j].boundary.buffer( 0.90 * reach, 3 ) ).intersection( footprint );
          if ( boundary.type() == Qgis::GeometryType::Unknown )
            boundary.convertGeometryCollectionToSubclass( Qgis::GeometryType::Line );
          const double length = boundary.length(), spacing = std::max( 0.19, cellSize );
          double measured = 0.0;
          for ( const auto &part : boundary.asGeometryCollection() )
          {
            const double run = part.length();
            if ( run < 0.72 * spacing )
              continue;
            const int count = std::max( 2, static_cast<int>( std::ceil( run / spacing ) ) );
            for ( int k = 0; k < count; ++k )
              if ( hasContinuousReturns( i, j, part.interpolate( ( k + 0.5 ) * run / count ).asPoint(), surfaces[i].plane,
                                         surfaces[j].plane, points, cellSize, &*section ) )
                measured += run / count;
          }
          if ( measured >= std::max( 0.18, 0.31 * length ) )
          {
            contact.trace = boundary;
            contact.kind = SeamKind::Smooth;
            contact.support = measured;
          }
        }
        if ( contact.trace.isEmpty() )
          continue;
        contacts.append( std::move( contact ) );
      }

    SurfaceGroups grouping( surfaces.size() );
    QVector<QVector<MeasuredRidge>> ridges( surfaces.size() );
    QVector<int> ranked( contacts.size() );
    std::iota( ranked.begin(), ranked.end(), 0 );
    std::stable_sort( ranked.begin(), ranked.end(), [&]( int a, int b ) { return contacts[a].support > contacts[b].support; } );
    const auto merge = [&]( SurfaceContact &contact, const QVector<MeasuredRidge> &newRidges ) {
      const int a = grouping.root( contact.first ), b = grouping.root( contact.second );
      if ( a == b )
      {
        ridges[a] += newRidges;
        contact.accepted = true;
        return;
      }
      if ( !ridges[a].isEmpty() && !ridges[b].isEmpty() && !ridgesContinue( ridges[a], ridges[b], cellSize )
           && !( ridgesContinue( ridges[a], newRidges, cellSize ) && ridgesContinue( ridges[b], newRidges, cellSize ) ) )
      {
        contact.separates = true;
        grouping.separate( a, b );
        return;
      }
      grouping.merge( a, b );
      if ( grouping.root( b ) == a )
      {
        ridges[a] += ridges[b];
        ridges[a] += newRidges;
        ridges[b].clear();
        contact.accepted = true;
      }
    };

    // Register platform and height-step boundaries before considering any
    // route through third-party fragments.
    for ( const auto &contact : std::as_const( contacts ) )
      if ( contact.separates )
        grouping.separate( contact.first, contact.second );

    // Establish measured roof ridges before weaker connections can link two roofs.
    for ( int id : std::as_const( ranked ) )
    {
      if ( canceled() )
        return {};
      auto &contact = contacts[id];
      if ( contact.kind == SeamKind::Ridge )
        merge( contact, ridgeRuns( contact, surfaces, cellSize ) );
    }
    for ( SeamKind kind : { SeamKind::Coplanar, SeamKind::Smooth } )
      for ( int id : std::as_const( ranked ) )
      {
        if ( canceled() )
          return {};
        if ( contacts[id].kind == kind )
          merge( contacts[id], {} );
      }

    protectEnclosedBreaks( contacts, surfaces, grouping, cellSize, canceled );
    if ( canceled() )
      return {};
    for ( const auto &contact : std::as_const( contacts ) )
      if ( contact.separates )
        grouping.separate( contact.first, contact.second );
    for ( int id : std::as_const( ranked ) )
    {
      if ( canceled() )
        return {};
      auto &contact = contacts[id];
      if ( contact.separates )
        continue;
      if ( contact.kind == SeamKind::PitchBreak )
        merge( contact, {} );
      if ( contact.kind == SeamKind::Valley )
      {
        const int a = grouping.root( contact.first ), b = grouping.root( contact.second );
        if ( a == b || ridgesContinue( ridges[a], ridges[b], cellSize ) )
          merge( contact, {} );
        else if ( !ridges[a].isEmpty() && !ridges[b].isEmpty() )
        {
          contact.separates = true;
          grouping.separate( a, b );
        }
      }
    }

    QVector<SurfaceGroup> groups( surfaces.size() );
    QVector<QVector<QgsGeometry>> pieces( surfaces.size() );
    for ( int i = 0; i < surfaces.size(); ++i )
    {
      const int root = grouping.root( i );
      groups[root].id = root;
      groups[root].members.append( i );
      pieces[root].append( surfaces[i].shape );
    }
    for ( auto &contact : contacts )
    {
      if ( canceled() )
        return {};
      const int a = grouping.root( contact.first ), b = grouping.root( contact.second );
      if ( contact.separates )
      {
        if ( a != b && contact.kind != SeamKind::Step )
        {
          groups[a].neighbors.insert( b );
          groups[b].neighbors.insert( a );
        }
        if ( diagnostics )
        {
          contact.separationDiagnostic = diagnostics->separateConnections.size();
          diagnostics->separateConnections.append( contact.measuredPlatform.isEmpty() ? contact.trace : contact.measuredPlatform.intersection( footprint ) );
        }
        continue;
      }
      if ( !contact.accepted )
      {
        if ( diagnostics )
          diagnostics->unverifiedConnections.append( contact.trace );
        continue;
      }
      if ( diagnostics )
        diagnostics->contourConnections.append( contact.trace );
      // Close a sampling gap only when the two surfaces belong to the same region.
      auto patch = contact.trace.buffer( 0.75 * reach, 3 ).intersection( surfaces[contact.first].shape.buffer( reach, 3 ) )
                   .intersection( surfaces[contact.second].shape.buffer( reach, 3 ) ).intersection( footprint );
      if ( !patch.isEmpty() )
        pieces[a].append( std::move( patch ) );
    }

    QVector<SurfaceGroup> result;
    for ( int i = 0; i < groups.size(); ++i )
    {
      if ( pieces[i].isEmpty() )
        continue;
      auto &group = groups[i];
      group.shape = pieces[i].size() == 1 ? pieces[i].first() : QgsGeometry::unaryUnion( pieces[i] );
      if ( group.shape.isEmpty() )
        continue;
      group.envelope = group.shape.removeInteriorRings();
      result.append( std::move( group ) );
    }
    fitOpenPlatformBoundary( result, contacts, grouping, footprint );
    recoverEnclosedRoofs( result, surfaces, points, cellSize, canceled, diagnostics );
    if ( canceled() )
      return {};
    splitClosedSeams( result, surfaces, cloud, points, canceled, diagnostics );
    if ( !canceled() )
      identifyFrustums( result, contacts, surfaces, grouping, cellSize, canceled );
    return result;
  }

  bool groupIsContained( const SurfaceGroup &inner, const SurfaceGroup &outer, const QVector<Surface> &surfaces, double cellSize )
  {
    if ( inner.envelope.area() >= 0.90 * outer.envelope.area() || !outer.envelope.boundingBox().intersects( inner.envelope.boundingBox() )
         || inner.envelope.intersection( outer.envelope ).area() < 0.96 * inner.envelope.area() )
      return false;

    const double clearance = std::max( 0.16, 0.75 * cellSize );
    int above = 0, below = 0, samples = 0;
    QgsGeos domain( outer.envelope.constGet() );
    domain.prepareGeometry();
    for ( int index : inner.members )
    {
      const auto &surface = surfaces[index];
      const int stride = std::max( 1, static_cast<int>( surface.points.size() / 32 ) );
      for ( int i = 0; i < surface.points.size(); i += stride )
      {
        const auto &point = surface.points[i];
        if ( !domain.contains( point.x(), point.y() ) )
          continue;
        const auto xy = QgsGeometry::fromPointXY( QgsPointXY( point ) );
        const Surface *nearest = nullptr;
        double distance = std::numeric_limits<double>::infinity();
        for ( int other : outer.members )
        {
          const auto &face = surfaces[other];
          const double separation = face.shape.distance( xy );
          if ( separation >= 0.0 && separation < distance )
          {
            nearest = &face;
            distance = separation;
          }
        }
        if ( !nearest )
          continue;
        const double difference = point.z() - heightAt( nearest->plane, QgsPointXY( point ) );
        above += difference > clearance;
        below += difference < -clearance;
        ++samples;
      }
    }
    return samples >= 5 && std::max( above, below ) >= 0.75 * samples;
  }

  // Vote on the whole connected building, before snapping any edges. A noisy
  // patch or an enclosed platform need not independently explain its perimeter.
  struct BoundarySupport
  {
    QVector<QgsGeometry> measured;
    double observedArea = 0.0;
    double straightArea = 0.0;
    double perimeter = 0.0;
    double longRuns = 0.0;
    double directionX = 0.0;
    double directionY = 0.0;

    bool add( QgsGeometry part, double cellSize )
    {
      measured.append( part );
      const double area = part.area();
      observedArea += area;
      const double previous = longRuns;
      // A fixed start vertex makes simplification independent of ring order.
      part.normalize();
      const auto bounds = part.boundingBox();
      const double span = std::hypot( bounds.width(), bounds.height() );
      const double tolerance = std::clamp( 2.5 * cellSize, 0.026 * span, 0.034 * span );
      const auto coarse = part.removeInteriorRings().simplify( tolerance );
      const auto edges = ringEdges( withoutCollinearCorners( coarse.asPolygon().value( 0 ) ) );
      const int n = edges.size();
      for ( int i = 0; i < n; ++i )
      {
        const auto &edge = edges[i];
        perimeter += edge.length;
        // A run which immediately doubles back is a spike, not a straight seam.
        const auto reverses = [&]( const BoundaryEdge &other ) {
          return edge.line.x * other.line.x + edge.line.y * other.line.y < -0.85;
        };
        if ( reverses( edges[( i + n - 1 ) % n] ) || reverses( edges[( i + 1 ) % n] ) )
          continue;
        if ( edge.length >= 0.33 * span )
          longRuns += edge.length;
        if ( edge.length < 0.18 * span )
          continue;
        // Parallel and perpendicular runs reinforce a common direction.
        // This is evidence only: no angles are imposed on the output.
        const double angle = 4.0 * std::atan2( edge.line.y, edge.line.x );
        directionX += edge.length * std::cos( angle );
        directionY += edge.length * std::sin( angle );
      }
      if ( longRuns == previous )
        return false;
      straightArea += area;
      return true;
    }

    bool reliable( double footprintArea ) const
    {
      if ( perimeter <= 0.0 )
        return false;
      const double straight = longRuns / perimeter;
      const double aligned = std::hypot( directionX, directionY ) / perimeter;
      if ( straight >= 0.50 || ( straight >= 0.14 && aligned >= 0.32 ) )
        return true;

      // A well surveyed roof can have noisy edges. Balance the two line
      // measures with actual coverage, counting overlapping patches just once.
      // Coverage alone cannot admit a curved roof.
      if ( footprintArea <= 0.0 || measured.size() < 2 )
        return false;
      const double lines = std::min( 1.0, straight / 0.25 ) + std::min( 1.0, aligned / 0.60 );
      if ( lines + std::min( 1.0, observedArea / footprintArea ) < 2.0 )
        return false;
      const double covered = QgsGeometry::unaryUnion( measured ).area();
      return lines + std::min( 1.0, covered / footprintArea ) >= 2.0;
    }
  };

  // Ground returns just inside a wall can form a small, very flat patch.
  // Only discard it if another measured roof overlaps it and has higher
  // returns at the same location. A lower adjoining roof is still valid.
  bool belowRoofAtWall( const QgsGeometry &part, double height, const QgsGeometry &component, double cellSize,
                        const SurfaceGroup &group, const QVector<SurfaceGroup> &groups, const QVector<Surface> &surfaces )
  {
    const double area = part.area();
    if ( area > 0.10 * component.area() )
      return false;
    const auto wall = QgsGeometry::fromPolylineXY( component.asPolygon().value( 0 ) );
    const double reach = std::max( 0.50, 3.0 * cellSize );
    if ( wall.distance( part ) > cellSize || part.intersection( wall.buffer( reach, 3 ) ).area() < 0.70 * area )
      return false;
    QgsGeos domain( part.constGet() );
    domain.prepareGeometry();
    for ( const auto &other : groups )
    {
      if ( other.id == group.id || other.shape.area() < 2.0 * area
           || !other.shape.boundingBox().intersects( part.boundingBox() )
           || other.shape.intersection( part ).area() < 0.70 * area )
        continue;
      int total = 0, above = 0;
      for ( int member : other.members )
        for ( const auto &point : surfaces[member].points )
          if ( domain.intersects( &point ) )
          {
            ++total;
            above += point.z() > height + std::max( 2.0, 6.0 * cellSize );
          }
      if ( total >= 7 && above >= 0.75 * total )
        return true;
    }
    return false;
  }

  QVector<RegionCandidate> groupCandidates( QVector<SurfaceGroup> &groups, const QVector<Surface> &surfaces, const QgsGeometry &footprint,
                                            const QVector<QgsGeometry> &components, double cellSize,
                                            QSet<int> &insets, const std::function<bool()> &canceled )
  {
    QVector<RegionCandidate> candidates;
    QVector<BoundarySupport> support( components.size() );
    for ( auto &group : groups )
    {
      if ( canceled() )
        return {};
      group.contained = std::any_of( groups.cbegin(), groups.cend(), [&]( const SurfaceGroup &outer ) {
        return &outer != &group && groupIsContained( group, outer, surfaces, cellSize );
      } );

      QVector<QgsPoint> points;
      for ( int member : group.members )
        points += surfaces[member].points;
      if ( group.resample )
      {
        QgsGeos domain( group.shape.constGet() );
        domain.prepareGeometry();
        points.erase( std::remove_if( points.begin(), points.end(), [&]( const auto &point ) { return !domain.intersects( &point ); } ), points.end() );
      }
      if ( points.size() < 7 )
        continue;
      const auto plane = BuildingRoof::fitLocalRoofPlane( points );
      const bool flat = plane.success && plane.normal[2] >= MinimumHorizontalNormal
                        && plane.rmse <= std::max( 0.09, 0.46 * cellSize );
      QVector<double> heights;
      heights.reserve( points.size() );
      for ( const auto &point : points )
        heights.append( point.z() );
      auto lower = heights.begin() + heights.size() / 8;
      std::nth_element( heights.begin(), lower, heights.end() );
      const double base = flat ? plane.origin.z() : *lower;

      for ( int i = 0; i < components.size(); ++i )
      {
        const auto &component = components[i];
        if ( !group.shape.boundingBox().intersects( component.boundingBox() ) )
          continue;
        const double minimumArea = group.contained || !group.frustumOutline.isEmpty() ? 0.55 : std::max( { 1.15, 0.018 * component.area(), 12.0 * cellSize * cellSize } );
        for ( auto part : polygons( group.shape.intersection( component ) ) )
        {
          // A drawing region can wrap around another roof and occupy little of its bounding box.
          if ( part.area() < minimumArea || !hasUsableSize( part, cellSize, 0.0 ) )
            continue;
          if ( flat && group.contained && group.frustumOutline.isEmpty()
               && belowRoofAtWall( part, base, component, cellSize, group, groups, surfaces ) )
            continue;
          const bool hasLongEdge = support[i].add( part, cellSize );
          RegionPriority priority = RegionPriority::Ordinary;
          if ( group.frustumOutline.isEmpty() && !group.contained && part.area() >= 0.78 * component.area() && coversEaves( component, part, 1.65 * cellSize ) )
          {
            part = fitOuterFootprint( component, part, cellSize );
            priority = RegionPriority::Footprint;
          }
          const bool entire = priority == RegionPriority::Footprint && part.isGeosEqual( footprint );
          candidates.append( { { std::move( part ), base, entire }, plane, i, priority, {}, flat, group.id, group.neighbors, hasLongEdge } );
        }
      }
    }
    // Only treat sparse observations as isolated insets. Decide this from
    // the original areas, never from what survived a shape filter.
    QSet<int> reliable;
    for ( int i = 0; i < components.size(); ++i )
    {
      const double area = components[i].area();
      const auto &s = support[i];
      if ( s.reliable( area ) )
        reliable.insert( i );
      if ( s.observedArea < 0.60 * area && s.straightArea < 0.50 * area && s.straightArea < s.observedArea )
        insets.insert( i );
    }
    candidates.erase( std::remove_if( candidates.begin(), candidates.end(), [&]( const RegionCandidate &candidate ) {
      return !reliable.contains( candidate.component ) || ( insets.contains( candidate.component ) && !candidate.hasLongEdge );
    } ), candidates.end() );
    return candidates;
  }

  struct DirectionVote
  {
    double angle;
    double weight;
    bool fromFootprint;
  };

  QVector<QgsPointXY> buildingDirections( const QVector<RegionCandidate> &regions, const QgsGeometry &footprint,
                                          int component, double cellSize )
  {
    QVector<DirectionVote> votes;
    const auto addBoundary = [&]( const QgsGeometry &geometry, bool building ) {
      const QgsGeometry coarse = building ? geometry : geometry.simplify( 1.30 * cellSize );
      const auto exterior = withoutCollinearCorners( coarse.asPolygon().value( 0 ) );
      const double minimumLength = std::max( 0.65, 3.65 * cellSize );
      for ( const auto &edge : ringEdges( exterior ) )
        if ( edge.length >= minimumLength )
          votes.append( { std::atan2( edge.line.y, edge.line.x ), edge.length * ( building ? 1.65 : 1.0 ), building } );
    };

    addBoundary( footprint, true );
    for ( const auto &region : regions )
      if ( region.component == component && region.priority != RegionPriority::Footprint )
        addBoundary( region.region.geometry, false );
    std::stable_sort( votes.begin(), votes.end(), []( const auto &a, const auto &b ) { return a.weight > b.weight; } );
    if ( votes.size() > 96 )
      votes.resize( 96 );

    constexpr double rightAngle = 1.570796326794896619;
    constexpr double neighborhood = 0.205; // About twelve degrees, counting both parallel and perpendicular edges.
    const auto angleDifference = []( double a, double b ) { return std::abs( std::remainder( a - b, rightAngle ) ); };
    QVector<QgsPointXY> directions;
    double primarySupport = 0.0;
    while ( !votes.isEmpty() && directions.size() < 3 )
    {
      DirectionVote best = votes.first();
      double strongest = 0.0;
      for ( const auto &candidate : std::as_const( votes ) )
      {
        const double support = std::accumulate( votes.cbegin(), votes.cend(), 0.0, [&]( double total, const auto &vote ) {
          return total + ( angleDifference( vote.angle, candidate.angle ) <= neighborhood ? vote.weight : 0.0 );
        } );
        if ( support > strongest )
        {
          strongest = support;
          best = candidate;
        }
      }
      if ( !directions.isEmpty() && strongest < 0.20 * primarySupport )
        break;

      const auto footprintAxis = std::find_if( votes.cbegin(), votes.cend(), [&]( const auto &vote ) {
        return vote.fromFootprint && angleDifference( vote.angle, best.angle ) <= 0.115;
      } );
      double axis = best.angle;
      if ( footprintAxis != votes.cend() )
        axis = footprintAxis->angle;
      else
      {
        double x = 0.0, y = 0.0;
        for ( const auto &vote : std::as_const( votes ) )
          if ( angleDifference( vote.angle, best.angle ) <= neighborhood )
          {
            x += vote.weight * std::cos( 4.0 * vote.angle );
            y += vote.weight * std::sin( 4.0 * vote.angle );
          }
        axis = 0.25 * std::atan2( y, x );
      }
      if ( directions.isEmpty() )
        primarySupport = strongest;
      directions.append( QgsPointXY( std::cos( axis ), std::sin( axis ) ) );

      votes.erase( std::remove_if( votes.begin(), votes.end(), [&]( const auto &vote ) {
                     return angleDifference( vote.angle, best.angle ) <= neighborhood;
                   } ), votes.end() );
    }
    return directions;
  }

  QgsGeometry regularizeRegion( RegionCandidate &region, const QgsGeometry &footprint, const QVector<QgsPointXY> &directions,
                                 double cellSize, const OcclusionEvidence *evidence )
  {
    const QgsGeometry &original = region.region.geometry;
    const QgsGeometry exteriorFit = region.priority == RegionPriority::Footprint ? original : regularized( original, cellSize, directions );
    QgsGeometry fitted = fitInteriorRings( exteriorFit, cellSize, directions, &footprint );
    if ( !footprint.contains( fitted ) )
      fitted = fitted.intersection( footprint );

    QVector<QgsGeometry> protectedAreas;
    if ( !region.lowerAreas.isEmpty() )
      protectedAreas.append( region.lowerAreas );
    if ( evidence )
    {
      // A simplification may only close a recess whose newly covered area has no substantial low returns.
      const double minimumArea = std::max( 0.40, 6.0 * cellSize * cellSize );
      for ( const auto &added : polygons( fitted.difference( original ) ) )
      {
        if ( added.area() < minimumArea )
          continue;
        double boxArea = 0.0, angle = 0.0, width = 0.0, height = 0.0;
        added.orientedMinimumBoundingBox( boxArea, angle, width, height );
        if ( std::min( width, height ) < std::max( 0.34, 1.50 * cellSize ) )
          continue;
        const auto samples = evidence->sample( added, region.plane );
        if ( samples.total >= 6 && samples.below >= 0.65 * samples.total )
          protectedAreas.append( added );
      }
    }
    // Fit the exclusion polygons before cutting, otherwise the raw point-cloud edge is copied back into the roof outline.
    const QgsGeometry cutouts = fitLowerCutouts( protectedAreas, cellSize, directions );
    region.lowerAreas = cutouts;
    const auto checkedOutline = [&]( QgsGeometry candidate ) {
      if ( !footprint.contains( candidate ) )
        candidate = candidate.intersection( footprint );
      if ( !cutouts.isEmpty() )
        candidate = candidate.difference( cutouts );
      const auto parts = polygons( candidate );
      if ( parts.size() != 1 || !parts.first().isGeosValid()
           || parts.first().intersection( original ).area() < 0.80 * std::max( original.area(), parts.first().area() ) )
        return QgsGeometry();
      return parts.first();
    };
    QgsGeometry result = checkedOutline( fitted );
    if ( !result.isEmpty() )
      return result;

    // Fitting an exterior and its openings together can split a narrow strip. Retry the openings against the original exterior first.
    result = checkedOutline( fitInteriorRings( original, cellSize, directions, &footprint ) );
    if ( !result.isEmpty() && result.constGet()->nCoordinates() < original.constGet()->nCoordinates() )
      return result;
    if ( region.priority != RegionPriority::Footprint )
    {
      const auto originalRings = original.asPolygon();
      for ( double fraction : { 0.80, 0.47, 0.24 } )
      {
        const QgsGeometry simpler = original.simplify( fraction * cellSize );
        if ( simpler.asPolygon().size() != originalRings.size() || simpler.difference( original ).area() > 0.025 * original.area() )
          continue;
        result = checkedOutline( fitInteriorRings( simpler, cellSize, directions, &footprint ) );
        if ( !result.isEmpty() && result.constGet()->nCoordinates() < original.constGet()->nCoordinates() )
          return result;
      }
    }
    return original;
  }

  struct SharedOutlineEdge
  {
    int a;
    int edgeA;
    int b;
    int edgeB;
    double length;
    double tolerance;
    QgsPointXY midpoint;
  };

  struct BoundaryReference
  {
    int outline;
    int edge;
  };

  struct SharedEdgeGroup
  {
    QVector<int> edges;
    QVector<int> matches;
    std::optional<FittedLine> line;
  };

  std::optional<FittedLine> fitSharedLine( const SharedEdgeGroup &group, const QVector<BoundaryReference> &references,
                                           const QVector<OutlineAdjustment> &outlines,
                                           const QVector<std::optional<FittedLine>> &eaves, double tolerance )
  {
    const BoundaryEdge *longest = nullptr;
    double nextLength = 0.0;
    std::optional<FittedLine> fixed;
    for ( int index : group.edges )
    {
      const auto ref = references[index];
      const auto &edge = outlines[ref.outline].edges[ref.edge];
      if ( !longest || edge.length > longest->length )
      {
        nextLength = longest ? longest->length : 0.0;
        longest = &edge;
      }
      else
        nextLength = std::max( nextLength, edge.length );
      if ( eaves[index] )
      {
        if ( fixed && ( lineDistance( *fixed, eaves[index]->center ) > 1e-6
                        || std::abs( fixed->x * eaves[index]->y - fixed->y * eaves[index]->x ) > 1e-7 ) )
          return std::nullopt;
        fixed = eaves[index];
      }
    }
    FittedLine line = fixed ? *fixed : longest->line;
    if ( !fixed && longest->length < 1.7 * nextLength )
    {
      const FittedLine &reference = longest->line;
      double weight = 0.0, dx = 0.0, dy = 0.0, x = 0.0, y = 0.0;
      for ( int index : group.edges )
      {
        const auto ref = references[index];
        const auto &edge = outlines[ref.outline].edges[ref.edge];
        const auto mid = pointOnLine( edge.line, edge.length * 0.5 );
        const double sign = edge.line.x * reference.x + edge.line.y * reference.y >= 0.0 ? 1.0 : -1.0;
        dx += sign * edge.line.x * edge.length;
        dy += sign * edge.line.y * edge.length;
        x += ( mid.x() - reference.center.x() ) * edge.length;
        y += ( mid.y() - reference.center.y() ) * edge.length;
        weight += edge.length;
      }
      const double length = std::hypot( dx, dy );
      line = { QgsPointXY( reference.center.x() + x / weight, reference.center.y() + y / weight ), dx / length, dy / length };
    }

    // Refit the whole group only while every contributing edge stays close to the common line.
    for ( int index : group.edges )
    {
      const auto ref = references[index];
      const auto &outline = outlines[ref.outline];
      const auto &edge = outline.edges[ref.edge];
      const double limit = 1.20 * std::min( tolerance, outline.eavesTolerance );
      if ( std::max( lineDistance( line, edge.line.center ), lineDistance( line, pointOnLine( edge.line, edge.length ) ) ) > limit )
        return std::nullopt;
    }
    return line;
  }

  struct EdgeSpan
  {
    int index = -1;
    double from = 0.0;
    double to = 0.0;
  };

  EdgeSpan matchingSpan( const QgsPolylineXY &ring, const FittedLine &line, const SharedOutlineEdge &match )
  {
    const double center = linePosition( line, match.midpoint );
    const double reach = 0.5 * match.length + match.tolerance;
    double longest = 0.0;
    EdgeSpan best;
    for ( int i = 0; i + 1 < ring.size(); ++i )
    {
      if ( lineDistance( line, ring[i] ) > 1e-6 || lineDistance( line, ring[i + 1] ) > 1e-6 )
        continue;
      const double from = linePosition( line, ring[i] ), to = linePosition( line, ring[i + 1] );
      const double overlap = std::min( center + reach, std::max( from, to ) ) - std::max( center - reach, std::min( from, to ) );
      if ( overlap > longest )
      {
        longest = overlap;
        best = { i, from, to };
      }
    }
    return best;
  }

  struct SharedSpan
  {
    EdgeSpan a;
    EdgeSpan b;
    double low;
    double high;
  };

  std::optional<SharedSpan> sharedSpan( const QgsPolylineXY &a, const QgsPolylineXY &b, const FittedLine &line,
                                       const SharedOutlineEdge &match )
  {
    const EdgeSpan ax = matchingSpan( a, line, match ), bx = matchingSpan( b, line, match );
    if ( ax.index < 0 || bx.index < 0 )
      return std::nullopt;
    const double low = std::max( std::min( ax.from, ax.to ), std::min( bx.from, bx.to ) );
    const double high = std::min( std::max( ax.from, ax.to ), std::max( bx.from, bx.to ) );
    if ( high - low < 0.52 * match.length )
      return std::nullopt;
    return SharedSpan{ ax, bx, low, high };
  }

  bool applySharedLine( QVector<OutlineAdjustment> &outlines, const SharedEdgeGroup &group, const FittedLine &line,
                        const QVector<SharedOutlineEdge> &matches, const QVector<BoundaryReference> &references,
                        const QVector<RegionCandidate> &regions, const QVector<QgsGeometry> &components )
  {
    auto proposed = outlines;
    QVector<bool> changed( outlines.size(), false );
    for ( int edge : group.edges )
    {
      const auto ref = references[edge];
      proposed[ref.outline].targets[ref.edge] = line;
      changed[ref.outline] = true;
    }

    for ( int i = 0; i < proposed.size(); ++i )
    {
      if ( !changed[i] )
        continue;
      const auto &region = regions[i];
      proposed[i].shape = checkedBoundaryFit( outlines[i], proposed[i].targets, components[region.component],
                                               region.lowerAreas, 2.4 * outlines[i].eavesTolerance );
      if ( proposed[i].shape.isEmpty() )
        return false;
    }

    for ( int index : group.matches )
    {
      const auto &match = matches[index];
      const auto &a = proposed[match.a].shape, &b = proposed[match.b].shape;
      if ( !sharedSpan( withoutCollinearCorners( a.asPolygon().value( 0 ) ), withoutCollinearCorners( b.asPolygon().value( 0 ) ), line, match ) )
        return false;
      const double before = outlines[match.a].shape.intersection( outlines[match.b].shape ).area();
      const double after = a.intersection( b ).area();
      if ( after > before + std::max( 0.01, 0.12 * match.tolerance * match.length )
           || before - after > 1.25 * match.tolerance * match.length )
        return false;
    }
    outlines = std::move( proposed );
    return true;
  }

  struct OutlineNodes
  {
    QgsPolygonXY polygon;
    QVector<std::optional<QgsPointXY>> vertices;
    QVector<QVector<QgsPointXY>> edgeNodes;
  };

  void insertSharedNodes( QVector<OutlineAdjustment> &outlines, const QVector<SharedEdgeGroup> &groups,
                          const QVector<SharedOutlineEdge> &matches )
  {
    QVector<OutlineNodes> plans;
    for ( const auto &outline : std::as_const( outlines ) )
    {
      auto polygon = outline.shape.asPolygon();
      for ( auto &ring : polygon )
        ring = withoutCollinearCorners( ring );
      const int count = std::max( 0, static_cast<int>( polygon.value( 0 ).size() ) - 1 );
      plans.append( { std::move( polygon ), QVector<std::optional<QgsPointXY>>( count ), QVector<QVector<QgsPointXY>>( count ) } );
    }

    constexpr double epsilon = 1e-6;
    QVector<QgsPointXY> junctions;
    for ( const auto &group : groups )
    {
      if ( !group.line )
        continue;
      const FittedLine &line = *group.line;
      QVector<QPair<int, EdgeSpan>> spans;
      QVector<double> positions;
      for ( int index : group.matches )
      {
        const auto &match = matches[index];
        const auto shared = sharedSpan( plans[match.a].polygon.first(), plans[match.b].polygon.first(), line, match );
        if ( !shared )
          continue;
        spans.append( qMakePair( match.a, shared->a ) );
        spans.append( qMakePair( match.b, shared->b ) );
        positions.append( shared->low );
        positions.append( shared->high );
      }
      std::sort( positions.begin(), positions.end() );

      double previous = -std::numeric_limits<double>::infinity();
      for ( double position : std::as_const( positions ) )
      {
        if ( position - previous <= epsilon )
          continue;
        previous = position;
        const QgsPointXY projected = pointOnLine( line, position );
        const auto existing = std::find_if( junctions.cbegin(), junctions.cend(), [&]( const QgsPointXY &point ) {
          return point.distance( projected ) <= epsilon;
        } );
        const QgsPointXY point = existing == junctions.cend() ? projected : *existing;
        if ( existing == junctions.cend() )
          junctions.append( point );
        for ( const auto &span : std::as_const( spans ) )
        {
          const EdgeSpan &side = span.second;
          if ( position < std::min( side.from, side.to ) - epsilon || position > std::max( side.from, side.to ) + epsilon )
            continue;
          OutlineNodes &plan = plans[span.first];
          if ( std::abs( side.from - position ) <= epsilon )
            plan.vertices[side.index] = point;
          else if ( std::abs( side.to - position ) <= epsilon )
            plan.vertices[( side.index + 1 ) % plan.vertices.size()] = point;
          else
            plan.edgeNodes[side.index].append( point );
        }
      }
    }

    for ( int i = 0; i < plans.size(); ++i )
    {
      auto &plan = plans[i];
      if ( plan.vertices.isEmpty() )
        continue;
      QgsPolylineXY ring;
      const auto &original = plan.polygon.first();
      for ( int side = 0; side < plan.vertices.size(); ++side )
      {
        ring.append( plan.vertices[side].value_or( original[side] ) );
        auto &nodes = plan.edgeNodes[side];
        std::sort( nodes.begin(), nodes.end(), [&]( const QgsPointXY &a, const QgsPointXY &b ) {
          return a.distance( original[side] ) < b.distance( original[side] );
        } );
        for ( const auto &point : std::as_const( nodes ) )
          if ( point.distance( ring.last() ) > epsilon )
            ring.append( point );
      }
      ring.append( ring.first() );
      plan.polygon[0] = std::move( ring );
      const QgsGeometry noded = QgsGeometry::fromPolygonXY( plan.polygon );
      if ( noded.isGeosValid() )
        outlines[i].shape = noded;
    }
  }

  void alignRegionBoundaries( QVector<RegionCandidate> &regions, const QVector<QgsGeometry> &components, double cellSize,
                              const std::function<bool()> &canceled, const OcclusionEvidence *evidence = nullptr )
  {
    QVector<QVector<BoundaryEdge>> buildingEdges;
    QVector<QVector<QgsPointXY>> directions;
    for ( int i = 0; i < components.size(); ++i )
    {
      buildingEdges.append( ringEdges( withoutCollinearCorners( components[i].asPolygon().value( 0 ) ) ) );
      directions.append( buildingDirections( regions, components[i], i, cellSize ) );
    }

    QVector<OutlineAdjustment> outlines;
    for ( RegionCandidate &candidate : regions )
    {
      if ( canceled() )
        return;
      const auto &footprint = components[candidate.component];
      const QgsGeometry fitted = candidate.region.entireFootprint ? candidate.region.geometry
                                 : regularizeRegion( candidate, footprint, directions[candidate.component], cellSize, candidate.hasPlane ? evidence : nullptr );
      auto outline = outlineAdjustment( fitted, cellSize );
      if ( candidate.priority != RegionPriority::Footprint )
        snapBuildingEdges( outline, buildingEdges[candidate.component], footprint, candidate.lowerAreas );
      outlines.append( std::move( outline ) );
    }

    QVector<SharedOutlineEdge> matches;
    const double maximumGap = std::clamp( 4.25 * cellSize, 0.30, 1.20 );
    const double connectedGap = std::clamp( 4.5 * cellSize, 0.42, 1.50 );
    for ( int a = 0; a < regions.size(); ++a )
      for ( int b = 0; b < a; ++b )
      {
        if ( canceled() )
          return;
        if ( regions[a].component != regions[b].component || regions[a].priority == RegionPriority::Footprint
             || regions[b].priority == RegionPriority::Footprint )
          continue;
        const auto &first = outlines[a], &second = outlines[b];
        const bool connected = regions[a].connectedGroups.contains( regions[b].groupId )
                               || regions[b].connectedGroups.contains( regions[a].groupId );
        const double tolerance = connected ? std::min( { connectedGap, 1.25 * first.eavesTolerance, 1.25 * second.eavesTolerance } )
                                           : std::min( { maximumGap, 1.1 * first.eavesTolerance, 1.1 * second.eavesTolerance } );
        if ( !first.shape.boundingBox().buffered( tolerance ).intersects( second.shape.boundingBox() ) )
          continue;
        const double minimumLength = std::max( 0.35, 1.75 * cellSize );
        for ( int i = 0; i < first.edges.size(); ++i )
          for ( int j = 0; j < second.edges.size(); ++j )
          {
            const auto &x = first.edges[i], &y = second.edges[j];
            const double dot = x.line.x * y.line.x + x.line.y * y.line.y;
            // Only opposite-facing exterior edges define a shared boundary between the regions.
            if ( dot * x.outside * y.outside > ( connected ? -0.985 : -0.990 ) || std::min( x.length, y.length ) < minimumLength )
              continue;
            const double start = linePosition( x.line, y.line.center );
            const double end = linePosition( x.line, pointOnLine( y.line, y.length ) );
            const double low = std::max( 0.0, std::min( start, end ) ), high = std::min( x.length, std::max( start, end ) );
            const double length = high - low;
            if ( length < std::max( minimumLength, 0.45 * std::min( x.length, y.length ) )
                 || lineDistance( y.line, pointOnLine( x.line, low ) ) > tolerance
                 || lineDistance( y.line, pointOnLine( x.line, high ) ) > tolerance )
              continue;
            matches.append( { a, i, b, j, length, tolerance, pointOnLine( x.line, 0.5 * ( low + high ) ) } );
          }
      }
    std::stable_sort( matches.begin(), matches.end(), []( const auto &a, const auto &b ) { return a.length > b.length; } );

    QVector<int> offsets, parents;
    QVector<BoundaryReference> references;
    QVector<std::optional<FittedLine>> eaves;
    QVector<SharedEdgeGroup> groups;
    for ( int i = 0; i < outlines.size(); ++i )
    {
      offsets.append( references.size() );
      for ( int edge = 0; edge < outlines[i].edges.size(); ++edge )
      {
        const int id = references.size();
        references.append( { i, edge } );
        parents.append( id );
        eaves.append( outlines[i].targets[edge] );
        groups.append( { { id }, {}, std::nullopt } );
      }
    }

    for ( int i = 0; i < matches.size(); ++i )
    {
      if ( canceled() )
        return;
      const auto &match = matches[i];
      const int a = rootOf( parents, offsets[match.a] + match.edgeA );
      const int b = rootOf( parents, offsets[match.b] + match.edgeB );
      SharedEdgeGroup proposed = groups[a];
      if ( a != b )
      {
        proposed.edges += groups[b].edges;
        proposed.matches += groups[b].matches;
      }
      proposed.matches.append( i );
      proposed.line = fitSharedLine( proposed, references, outlines, eaves, std::max( maximumGap, match.tolerance ) );
      if ( !proposed.line || !applySharedLine( outlines, proposed, *proposed.line, matches, references, regions, components ) )
        continue;
      groups[a] = std::move( proposed );
      if ( a != b )
      {
        parents[b] = a;
        groups[b] = {};
      }
    }
    insertSharedNodes( outlines, groups, matches );

    for ( int i = 0; i < regions.size(); ++i )
      regions[i].region.geometry = outlines[i].shape;

    regions.erase( std::remove_if( regions.begin(), regions.end(), []( const RegionCandidate &candidate ) {
      return candidate.region.geometry.isEmpty() || !candidate.region.geometry.isGeosValid();
    } ), regions.end() );
  }

  void matchEnclosedSeams( QVector<RegionCandidate> &regions, const QVector<QgsGeometry> &components, double cellSize,
                           const std::function<bool()> &canceled )
  {
    const double reach = std::max( 0.22, 2.15 * cellSize );
    QSet<int> matchedChildren;
    for ( auto &outer : regions )
    {
      if ( canceled() )
        return;
      auto rings = outer.region.geometry.asPolygon();
      if ( rings.size() < 2 )
        continue;
      for ( int i = 1; i < rings.size(); ++i )
      {
        const auto hole = QgsGeometry::fromPolygonXY( { rings[i] } );
        if ( !components[outer.component].contains( hole ) )
          continue; // A courtyard in the source footprint is not a roof seam.
        int bestInner = -1;
        std::tuple<bool, double, double> bestScore;
        QgsGeometry bestShape;
        QgsPolylineXY bestBoundary;
        for ( int j = 0; j < regions.size(); ++j )
        {
          const auto &inner = regions[j];
          if ( &inner == &outer || inner.component != outer.component || matchedChildren.contains( j ) )
            continue;
          const auto boundary = inner.region.geometry.asPolygon().value( 0 );
          if ( boundary.size() < 4 )
            continue;
          const auto innerOutline = QgsGeometry::fromPolygonXY( { boundary } );
          if ( !hole.boundingBox().intersects( innerOutline.boundingBox() ) )
            continue;
          const bool connected = outer.connectedGroups.contains( inner.groupId ) || inner.connectedGroups.contains( outer.groupId );
          const double overlap = hole.intersection( innerOutline ).area() / std::max( hole.area(), innerOutline.area() );
          if ( overlap < ( connected ? 0.45 : 0.70 ) )
            continue;
          // If group links were lost during fitting, require a close geometric
          // match to the existing hole before changing the shared ring.
          const double displacement = hole.hausdorffDistance( innerOutline );
          if ( displacement < 0.0 || displacement > ( connected ? 2.10 : 1.55 ) * reach )
            continue;
          const auto score = std::make_tuple( connected, overlap, -displacement );
          if ( bestInner >= 0 && score <= bestScore )
            continue;
          auto proposed = rings;
          proposed[i] = boundary;
          auto shape = QgsGeometry::fromPolygonXY( proposed );
          if ( !shape.isGeosValid() )
            continue;
          bestInner = j;
          bestScore = score;
          bestShape = std::move( shape );
          bestBoundary = boundary;
        }
        if ( bestInner >= 0 )
        {
          rings[i] = std::move( bestBoundary );
          outer.region.geometry = std::move( bestShape );
          outer.region.entireFootprint = false;
          matchedChildren.insert( bestInner );
        }
      }
    }
  }

  struct ContinuedPlane
  {
    Plane fit;
    QVector<QgsPoint> points;
  };

  struct RegionObservation
  {
    QgsPoint point;
    int groupId;
  };

  struct RegionModel
  {
    QgsGeometry outline;
    FittedLine axis;
    QVector<double> heights;
    QVector<int> exposedPlane;
    double eaves;
    int planeCount;
    int supported;
  };

  QVector<ContinuedPlane> continuedPlanes( const QVector<const Surface *> &faces, double tolerance )
  {
    QVector<ContinuedPlane> planes;
    for ( const auto *face : faces )
    {
      const auto &fit = face->plane;
      auto found = std::find_if( planes.begin(), planes.end(), [&]( const auto &plane ) {
        const auto &p = plane.fit;
        const double alignment = p.normal[0] * fit.normal[0] + p.normal[1] * fit.normal[1] + p.normal[2] * fit.normal[2];
        return alignment >= 0.996
               && std::abs( heightAt( p, QgsPointXY( fit.origin ) ) - fit.origin.z() ) * p.normal[2] <= tolerance
               && std::abs( heightAt( fit, QgsPointXY( p.origin ) ) - p.origin.z() ) * fit.normal[2] <= tolerance;
      } );
      if ( found == planes.end() )
        planes.append( { fit, face->points } );
      else
        found->points += face->points;
    }
    std::stable_sort( planes.begin(), planes.end(), []( const auto &a, const auto &b ) { return a.points.size() > b.points.size(); } );
    // Bound the hypothesis search. Smaller point sets still participate in
    // scoring the models and in the ordinary face grouping.
    if ( planes.size() > 18 )
      planes.resize( 18 );
    for ( auto &plane : planes )
    {
      const auto fit = BuildingRoof::fitLocalRoofPlane( plane.points );
      if ( fit.success && fit.normal[2] >= MinimumUpwardNormal && fit.rmse <= tolerance )
        plane.fit = fit;
    }
    return planes;
  }

  std::optional<RegionModel> fitContinuedRegion( const ContinuedPlane &first, const ContinuedPlane *second,
                                                 const QgsGeometry &component, const QVector<RegionObservation> &observations,
                                                 double cellSize, double tolerance, const std::function<bool()> &canceled )
  {
    const auto &a = first.fit;
    double nx = directionalSlope( a, 1.0, 0.0 ), ny = directionalSlope( a, 0.0, 1.0 );
    const double slope = std::hypot( nx, ny );
    if ( second )
    {
      const double bx = directionalSlope( second->fit, 1.0, 0.0 ), by = directionalSlope( second->fit, 0.0, 1.0 );
      if ( slope < 0.065 || std::hypot( bx, by ) < 0.065
           || nx * bx + ny * by > -0.78 * slope * std::hypot( bx, by ) )
        return std::nullopt;
      nx -= bx;
      ny -= by;
    }
    else if ( slope < 0.06 )
    {
      // A nearly level continuation follows the measured footprint directions.
      double area = 0.0, angle = 0.0, width = 0.0, height = 0.0;
      const auto box = component.orientedMinimumBoundingBox( area, angle, width, height ).asPolygon().value( 0 );
      if ( box.size() < 4 )
        return std::nullopt;
      nx = box[1].y() - box[0].y();
      ny = box[0].x() - box[1].x();
    }
    const double length = std::hypot( nx, ny );
    if ( length <= 1e-8 )
      return std::nullopt;
    nx /= length;
    ny /= length;
    const QgsPointXY origin( a.origin );
    const FittedLine axis{ origin, -ny, nx };
    const auto across = [&]( const QgsPointXY &xy ) {
      return ( xy.x() - origin.x() ) * nx + ( xy.y() - origin.y() ) * ny;
    };
    QVector<double> along, cross, z;
    int planeNumber = 0;
    for ( const auto *plane : { &first, second } )
    {
      if ( !plane )
        break;
      if ( plane->points.size() < 16 )
        return std::nullopt;
      const auto *other = planeNumber++ == 0 ? second : &first;
      int correctSide = 0;
      for ( const auto &point : plane->points )
      {
        const QgsPointXY xy( point );
        correctSide += !other || heightAt( plane->fit, xy ) <= heightAt( other->fit, xy ) + tolerance;
        along.append( linePosition( axis, xy ) );
        cross.append( across( xy ) );
        z.append( point.z() );
      }
      if ( correctSide < 0.78 * plane->points.size() )
        return std::nullopt;
    }

    const auto limits = [cellSize]( QVector<double> &values ) {
      std::sort( values.begin(), values.end() );
      const int trim = values.size() / 100;
      return std::array<double, 2>{ values[trim] - 0.85 * cellSize, values[values.size() - 1 - trim] + 0.85 * cellSize };
    };
    const auto xr = limits( along ), yr = limits( cross );
    const auto corner = [&]( double u, double v ) {
      const auto p = pointOnLine( axis, u );
      return QgsPointXY( p.x() + nx * v, p.y() + ny * v );
    };
    const auto box = QgsGeometry::fromPolygonXY( { { corner( xr[0], yr[0] ), corner( xr[1], yr[0] ), corner( xr[1], yr[1] ),
                                                      corner( xr[0], yr[1] ), corner( xr[0], yr[0] ) } } );
    QgsGeometry outline = box.intersection( component );
    if ( polygons( outline ).size() != 1 || outline.area() < std::max( 1.20, 0.035 * component.area() ) || !hasUsableSize( outline, cellSize ) )
      return std::nullopt;
    if ( outline.area() >= 0.91 * component.area() && coversEaves( component, outline, 1.70 * cellSize ) )
      outline = component;

    auto lower = z.begin() + z.size() / 8;
    std::nth_element( z.begin(), lower, z.end() );
    RegionModel model{ outline, axis, {}, {}, *lower, second ? 2 : 1, 0 };
    model.heights.fill( std::numeric_limits<double>::quiet_NaN(), observations.size() );
    model.exposedPlane.fill( -1, observations.size() );
    QgsGeos domain( outline.constGet() );
    domain.prepareGeometry();
    int inside = 0, contradicted = 0;
    for ( int i = 0; i < observations.size(); ++i )
    {
      if ( i % 512 == 0 && canceled() )
        return std::nullopt;
      const auto &point = observations[i].point;
      if ( !domain.intersects( &point ) )
        continue;
      ++inside;
      const QgsPointXY xy( point );
      const double zA = heightAt( a, xy ), zB = second ? heightAt( second->fit, xy ) : zA;
      const double predicted = std::min( zA, zB );
      model.heights[i] = predicted;
      model.exposedPlane[i] = second && zB < zA ? 1 : 0;
      model.supported += std::abs( point.z() - predicted ) <= tolerance;
      // An unseen continuation may lie below measured returns in a crossing.
      // A model well above the observed surface would invent roof geometry.
      contradicted += predicted - point.z() > 1.35 * tolerance;
    }
    if ( model.supported < std::max( 25.0, 0.26 * inside ) || contradicted > 0.13 * inside )
      return std::nullopt;
    return model;
  }

  bool continuesBeyond( const RegionModel &main, const RegionModel &local, const QVector<RegionObservation> &points,
                        double cellSize, double tolerance )
  {
    const auto ring = local.outline.asPolygon().value( 0 );
    if ( ring.size() < 4 )
      return false;
    double low = std::numeric_limits<double>::infinity(), high = -low;
    for ( const auto &xy : ring )
    {
      const double position = linePosition( main.axis, xy );
      low = std::min( low, position );
      high = std::max( high, position );
    }
    int before = 0, after = 0;
    for ( int i = 0; i < points.size(); ++i )
    {
      const auto &point = points[i].point;
      if ( !std::isfinite( main.heights[i] ) || std::abs( point.z() - main.heights[i] ) > tolerance )
        continue;
      const double at = linePosition( main.axis, QgsPointXY( point ) );
      before += at < low - cellSize;
      after += at > high + cellSize;
    }
    const int minimum = std::max( 8, main.supported / 22 );
    return before >= minimum && after >= minimum;
  }

  QVector<int> selectOverlappingModels( const QVector<RegionModel> &models, const QVector<RegionObservation> &points,
                                       double cellSize, double tolerance, const std::function<bool()> &canceled )
  {
    if ( models.size() < 2 )
      return {};
    QVector<int> ranked( models.size() );
    std::iota( ranked.begin(), ranked.end(), 0 );
    std::stable_sort( ranked.begin(), ranked.end(), [&]( int a, int b ) {
      return models[a].supported > models[b].supported;
    } );

    for ( int primary : std::as_const( ranked ) )
    {
      const auto &main = models[primary];
      QVector<int> chosen{ primary };
      QVector<double> covered = main.heights;
      for ( int id : std::as_const( ranked ) )
      {
        if ( canceled() )
          return {};
        const auto &local = models[id];
        if ( id == primary || local.outline.area() >= 0.89 * main.outline.area()
             || main.outline.intersection( local.outline ).area() < 0.65 * local.outline.area() )
          continue;
        int upperSupport[2] = { 0, 0 };
        int lowerSupport = 0, added = 0, contradicted = 0, intersections = 0;
        for ( int i = 0; i < points.size(); ++i )
        {
          const double base = main.heights[i], extra = local.heights[i];
          if ( !std::isfinite( base ) || !std::isfinite( extra ) )
            continue;
          ++intersections;
          const double z = points[i].point.z();
          if ( std::abs( z - base ) <= tolerance && base >= extra + tolerance )
            ++lowerSupport;
          if ( z - covered[i] > tolerance && std::abs( z - extra ) <= tolerance && extra > base + tolerance )
          {
            ++added;
            ++upperSupport[local.exposedPlane[i]];
          }
          contradicted += std::max( covered[i], extra ) - z > 1.35 * tolerance;
        }
        if ( added < std::max( 18.0, 0.11 * intersections ) || lowerSupport < std::max( 12.0, 0.07 * intersections )
             || contradicted > 0.14 * intersections || ( local.planeCount == 2 && std::min( upperSupport[0], upperSupport[1] ) < 5 )
             || !continuesBeyond( main, local, points, cellSize, tolerance ) )
          continue;
        chosen.append( id );
        for ( int i = 0; i < points.size(); ++i )
          if ( std::isfinite( local.heights[i] ) )
            covered[i] = std::isfinite( covered[i] ) ? std::max( covered[i], local.heights[i] ) : local.heights[i];
      }
      if ( chosen.size() > 1 )
        return chosen;
    }
    return {};
  }

  void decomposeOverlappingRegions( QVector<RegionCandidate> &regions, const QVector<SurfaceGroup> &groups,
                                    const QVector<Surface> &surfaces, const QgsGeometry &footprint, const QVector<QgsGeometry> &components,
                                    const QSet<int> &insets, double cellSize, const std::function<bool()> &canceled )
  {
    const double tolerance = std::max( 0.14, 0.68 * cellSize );
    int nextId = surfaces.size();
    for ( const auto &group : groups )
      nextId = std::max( nextId, group.id + 1 );

    for ( int component = 0; component < components.size(); ++component )
    {
      if ( insets.contains( component ) || std::none_of( regions.cbegin(), regions.cend(), [component]( const auto &r ) { return r.component == component; } ) )
        continue;
      QVector<const Surface *> faces;
      QVector<RegionObservation> observations;
      QSet<int> used, available;
      QgsGeos domain( components[component].constGet() );
      domain.prepareGeometry();
      for ( const auto &group : groups )
      {
        if ( canceled() )
          return;
        if ( group.contained || group.resample || group.frustumTop >= 0 || !group.frustumOutline.isEmpty()
             || !group.shape.boundingBox().intersects( components[component].boundingBox() ) )
          continue;
        const auto ratio = group.shape.intersection( components[component] ).area() / group.shape.area();
        if ( ratio < 0.90 )
          continue;
        available.insert( group.id );
        for ( int member : group.members )
        {
          if ( used.contains( member ) )
            continue;
          used.insert( member );
          const auto &face = surfaces[member];
          if ( face.points.size() >= 16 )
            faces.append( &face );
          const int stride = std::max( 1, static_cast<int>( face.points.size() / 1800 ) );
          for ( int k = 0; k < face.points.size(); k += stride )
            if ( domain.intersects( &face.points[k] ) )
              observations.append( { face.points[k], group.id } );
        }
      }
      if ( faces.size() < 3 )
        continue;
      const auto planes = continuedPlanes( faces, tolerance );
      if ( planes.size() < 3 )
        continue;
      QVector<RegionModel> models;
      for ( int i = 0; i < planes.size(); ++i )
      {
        if ( canceled() )
          return;
        if ( auto model = fitContinuedRegion( planes[i], nullptr, components[component], observations, cellSize, tolerance, canceled ) )
          models.append( std::move( *model ) );
        for ( int j = 0; j < i; ++j )
          if ( auto model = fitContinuedRegion( planes[i], &planes[j], components[component], observations, cellSize, tolerance, canceled ) )
            models.append( std::move( *model ) );
      }
      const auto chosen = selectOverlappingModels( models, observations, cellSize, tolerance, canceled );
      if ( chosen.isEmpty() )
        continue;
      QVector<QgsGeometry> outlines;
      for ( int id : chosen )
        outlines.append( models[id].outline );
      const auto coverage = QgsGeometry::unaryUnion( outlines );
      QHash<int, QPair<int, int>> groupSupport;
      for ( int i = 0; i < observations.size(); ++i )
      {
        double roofHeight = -std::numeric_limits<double>::infinity();
        for ( int id : chosen )
          if ( std::isfinite( models[id].heights[i] ) )
            roofHeight = std::max( roofHeight, models[id].heights[i] );
        auto &counts = groupSupport[observations[i].groupId];
        ++counts.first;
        counts.second += std::abs( observations[i].point.z() - roofHeight ) <= tolerance;
      }
      const auto discard = [&]( const RegionCandidate &region ) {
        if ( region.component != component || !available.contains( region.groupId ) )
          return false;
        const auto counts = groupSupport.value( region.groupId );
        return counts.first > 0 && counts.second >= 0.82 * counts.first
               && region.region.geometry.intersection( coverage ).area() >= 0.90 * region.region.geometry.area();
      };
      const auto reused = std::remove_if( regions.begin(), regions.end(), discard );
      if ( reused == regions.end() )
        continue;
      regions.erase( reused, regions.end() );
      for ( int id : chosen )
      {
        const auto &model = models[id];
        const bool whole = model.outline.isGeosEqual( footprint );
        const auto priority = model.outline.isGeosEqual( components[component] ) ? RegionPriority::Footprint : RegionPriority::Ordinary;
        regions.append( { { model.outline, model.eaves, whole }, {}, component, priority, {}, false, nextId++, {} } );
      }
    }
  }

  // Clipping can insert straight-line nodes or a narrow tooth on a shared edge.
  // Drop a tooth only when both rings can replace it by the very same segment.
  void tidyClippedOutlines( QVector<QgsGeometry> &outlines, double cellSize, bool refit = false, double straightTolerance = 0.0 )
  {
    struct Vertex
    {
      QgsPointXY a, b;
      int owner = -1;
      int uses = 0;
      bool shared = false;
    };
    QHash<QgsPointXY, Vertex> nodes;
    QSet<QgsPointXY> tips;
    QVector<QgsMultiPolygonXY> faces;
    for ( int i = 0; i < outlines.size(); ++i )
    {
      const auto &g = outlines[i];
      faces.append( g.isEmpty() ? QgsMultiPolygonXY() : g.isMultipart() ? g.asMultiPolygon() : QgsMultiPolygonXY{ g.asPolygon() } );
      for ( const auto &face : faces.constLast() )
        for ( const auto &ring : face )
        {
          const int n = ring.size() - 1;
          for ( int j = 0; j < n; ++j )
          {
            const auto &p = ring[j], &a = ring[( j + n - 1 ) % n], &b = ring[j + 1];
            auto &node = nodes[p];
            if ( node.uses++ == 0 )
            {
              node.a = a;
              node.b = b;
              node.owner = i;
            }
            else
              node.shared = node.owner != i && ( ( a == node.a && b == node.b ) || ( a == node.b && b == node.a ) );
          }
        }
    }
    const double width = std::clamp( cellSize, 0.08, 0.30 );
    for ( auto it = nodes.cbegin(); it != nodes.cend(); ++it )
    {
      const auto &v = it.value();
      if ( v.uses != 2 || !v.shared )
        continue;
      const auto &p = it.key();
      const double ax = v.a.x() - p.x(), ay = v.a.y() - p.y();
      const double bx = v.b.x() - p.x(), by = v.b.y() - p.y();
      const double a = std::hypot( ax, ay ), b = std::hypot( bx, by );
      const double dot = ax * bx + ay * by;
      // A seam can double back along a much longer edge. Measure the
      // transverse width of the spike even when its endpoints are far apart.
      if ( ( dot > 0.94 * a * b && v.a.distance( v.b ) <= width )
           || ( dot > ( refit ? 0.97 : 0.99 ) * a * b && std::abs( ax * by - ay * bx ) <= ( refit ? 3.0 : 2.0 ) * width * std::max( a, b ) ) )
        tips.insert( p );
    }
    // Keep a shared point if it is a corner of any face, including a T junction.
    QSet<QgsPointXY> corners;
    for ( const auto &polygons : std::as_const( faces ) )
      for ( const auto &polygon : polygons )
        for ( auto ring : polygon )
        {
          if ( !tips.isEmpty() )
          {
            ring.removeLast();
            ring.erase( std::remove_if( ring.begin(), ring.end(), [&]( const auto &p ) { return tips.contains( p ); } ), ring.end() );
            if ( ring.size() < 3 )
              return;
            ring.append( ring.first() );
          }
          for ( const auto &p : withoutCollinearCorners( ring, straightTolerance ) )
            corners.insert( p );
          // Approximate straightening is only safe inside a shared chain.
          // Always retain walls and junctions, even on nearly straight runs.
          if ( straightTolerance > 0.0 )
            for ( const auto &p : std::as_const( ring ) )
            {
              const auto &v = nodes.constFind( p ).value();
              if ( v.uses != 2 || !v.shared )
                corners.insert( p );
            }
        }
    auto updated = outlines;
    QVector<QgsGeometry> before, after;
    double sum = 0.0;
    for ( int i = 0; i < faces.size(); ++i )
    {
      bool changed = false;
      for ( auto &polygon : faces[i] )
        for ( auto &ring : polygon )
        {
          QgsPolylineXY kept;
          for ( int j = 0; j + 1 < ring.size(); ++j )
            if ( corners.contains( ring[j] ) )
              kept.append( ring[j] );
          if ( kept.size() + 1 == ring.size() )
            continue;
          if ( kept.size() < 3 )
            return;
          kept.append( kept.first() );
          ring.swap( kept );
          changed = true;
        }
      if ( !changed )
        continue;
      auto shape = outlines[i].isMultipart() ? QgsGeometry::fromMultiPolygonXY( faces[i] ) : QgsGeometry::fromPolygonXY( faces[i].first() );
      if ( !shape.isGeosValid() || std::abs( shape.area() - outlines[i].area() ) > 0.02 * outlines[i].area() )
        return;
      before.append( outlines[i] );
      after.append( shape );
      sum += shape.area();
      updated[i] = std::move( shape );
    }
    if ( after.isEmpty() )
      return;
    const auto merged = QgsGeometry::unaryUnion( after );
    if ( merged.isEmpty() || std::abs( sum - merged.area() ) > sum * 1e-8 )
      return;
    const auto difference = merged.symDifference( QgsGeometry::unaryUnion( before ) );
    if ( difference.isNull() || difference.area() > sum * 1e-8 )
      return;
    outlines.swap( updated );
  }

  bool completePartition( const QgsGeometry &footprint, const QVector<QgsGeometry> &outlines )
  {
    const double area = footprint.area();
    const double roundoff = 1e-10 * area;
    double sum = 0.0;
    for ( const auto &shape : outlines )
    {
      if ( shape.isEmpty() || shape.type() != Qgis::GeometryType::Polygon || !shape.isGeosValid() )
        return false;
      sum += shape.area();
    }
    if ( std::abs( sum - area ) > roundoff )
      return false;
    const auto coverage = QgsGeometry::unaryUnion( outlines );
    if ( coverage.isEmpty() || std::abs( sum - coverage.area() ) > roundoff )
      return false;
    const auto delta = coverage.symDifference( footprint );
    return !delta.isNull() && delta.area() <= roundoff;
  }

  // Split the original walls at the actual seam endpoints. Clipped copies of
  // the same wall can differ by a few ulps and polygonize into long slivers.
  QgsGeometry drawingNetwork( const QgsGeometry &footprint, const QVector<QgsGeometry> &outlines,
                              const std::function<bool()> &canceled )
  {
    constexpr double epsilon = 1e-7;
    QVector<BoundaryEdge> walls;
    QVector<QgsPointXY> ends;
    for ( const auto &ring : footprint.asPolygon() )
    {
      walls += ringEdges( ring );
      ends += ring.mid( 1 );
    }
    QVector<QgsPolylineXY> cuts( walls.size() );
    QgsMultiPolylineXY segments;
    for ( const auto &outline : outlines )
      for ( const auto &part : polygons( outline ) )
        for ( const auto &ring : part.asPolygon() )
          for ( int i = 1; i < ring.size(); ++i )
          {
            if ( canceled() )
              return {};
            auto a = ring[i - 1], b = ring[i];
            if ( a.distance( b ) <= epsilon )
              continue;
            bool onWall = false;
            for ( int j = 0; j < walls.size(); ++j )
            {
              const auto &wall = walls[j];
              const auto touches = [&]( QgsPointXY &p ) {
                const double t = linePosition( wall.line, p );
                if ( t < -epsilon || t > wall.length + epsilon || lineDistance( wall.line, p ) > epsilon )
                  return false;
                if ( t <= epsilon )
                  p = wall.line.center;
                else if ( t >= wall.length - epsilon )
                  p = ends[j];
                else
                  cuts[j].append( p );
                return true;
              };
              const bool first = touches( a ), second = touches( b );
              onWall |= first && second;
            }
            if ( !onWall )
              segments.append( QgsPolylineXY{ a, b } );
          }
    for ( int i = 0; i < walls.size(); ++i )
    {
      const auto &wall = walls[i];
      auto &points = cuts[i];
      std::sort( points.begin(), points.end(), [&]( const auto &a, const auto &b ) {
        return linePosition( wall.line, a ) < linePosition( wall.line, b );
      } );
      points.erase( std::unique( points.begin(), points.end() ), points.end() );
      points.prepend( wall.line.center );
      points.append( ends[i] );
      segments.append( points );
    }
    return QgsGeometry::fromMultiPolylineXY( segments ).node();
  }

  // Node all measured seams and walls together. Both sides of a seam then
  // come from the same segments, including intersections at oblique angles.
  bool fitSharedOutlines( const QgsGeometry &footprint, QVector<QgsGeometry> &outlines, double cellSize,
                          bool partial, const std::function<bool()> &canceled, const QVector<QgsGeometry> &territories = {} )
  {
    const auto network = drawingNetwork( footprint, outlines, canceled );
    if ( network.isEmpty() || canceled() )
      return false;
    const auto cells = QgsGeometry::polygonize( { network } ).asGeometryCollection();
    QVector<QVector<QgsGeometry>> pieces( outlines.size() );
    QVector<QgsGeometry> gaps;
    for ( const auto &cell : cells )
    {
      if ( canceled() )
        return false;
      const auto sample = cell.pointOnSurface();
      if ( sample.isEmpty() || !footprint.contains( sample ) )
        continue; // Outside the building or in an original courtyard.

      // Smaller (nested) regions have priority. Defer sub-sample slivers
      // until their neighbours are known, to avoid disconnected specks.
      int owner = -1;
      if ( cell.area() >= cellSize * cellSize )
      {
        // Fitted lines propose a new subdivision. Preserve ownership by
        // measuring how much of each cell belonged to each original face.
        double best = 0.0;
        for ( int i = 0; i < outlines.size(); ++i )
        {
          if ( !territories.isEmpty() )
          {
            if ( !territories[i].boundingBox().intersects( cell.boundingBox() ) )
              continue;
            const double area = territories[i].intersection( cell ).area();
            if ( area > best )
            {
              best = area;
              owner = i;
            }
          }
          else if ( outlines[i].contains( sample ) )
          {
            owner = i;
            break;
          }
        }
      }
      if ( owner < 0 )
        gaps.append( cell );
      else
        pieces[owner].append( cell );
    }

    // Measure contact on the noded cells, not the original uncut lines:
    // roundoff at an intersection can put a new endpoint just off the old line.
    while ( !gaps.isEmpty() )
    {
      const int before = gaps.size();
      for ( int g = gaps.size() - 1; g >= 0; --g )
      {
        if ( canceled() )
          return false;
        const auto &gap = gaps[g];
        int owner = -1, adjacent = 0;
        double longest = 0.0;
        for ( int i = 0; i < pieces.size(); ++i )
        {
          double contact = 0.0;
          for ( const auto &piece : std::as_const( pieces[i] ) )
            if ( piece.boundingBox().intersects( gap.boundingBox() ) )
              contact += gap.intersection( piece ).length();
          if ( contact <= 0.0 )
            continue;
          ++adjacent;
          if ( contact > longest )
          {
            longest = contact;
            owner = i;
          }
        }
        if ( owner < 0 || ( partial && gap.area() > cellSize * cellSize
                            && ( adjacent < 2 || gap.area() > 3.0 * cellSize * longest ) ) )
          continue;
        pieces[owner].append( gaps.takeAt( g ) );
      }
      if ( gaps.size() == before )
        break; // Leave unsupported parts of a partial roof unmodelled.
    }

    QVector<QgsGeometry> fitted;
    QVector<int> owners;
    // Dissolving adjacent cells in opposite directions can leave two copies
    // of a junction a few ulps apart. Reuse one actual coordinate (wall
    // vertices first), without rounding the roof onto a grid.
    std::map<std::pair<qint64, qint64>, QgsPoint> junctions;
    const auto sharedPoint = [&]( const QgsPoint &p ) {
      const auto key = std::make_pair( std::llround( p.x() * 1e8 ), std::llround( p.y() * 1e8 ) );
      return junctions.emplace( key, p ).first->second;
    };
    for ( auto it = footprint.vertices(); it.hasNext(); )
      sharedPoint( it.next() );
    for ( int i = 0; i < pieces.size(); ++i )
    {
      if ( canceled() )
        return false;
      if ( pieces[i].isEmpty() )
        continue; // Completely covered by an earlier, smaller region.
      auto shape = QgsGeometry::unaryUnion( pieces[i] );
      shape.transformVertices( sharedPoint );
      shape.removeDuplicateNodes( 1e-7 );
      if ( shape.isEmpty() || !shape.isGeosValid() )
        return false;
      owners.append( i );
      fitted.append( std::move( shape ) );
    }
    if ( fitted.isEmpty() )
      return false;
    const auto noded = fitted;
    tidyClippedOutlines( fitted, cellSize );
#if GEOS_VERSION_MAJOR > 3 || ( GEOS_VERSION_MAJOR == 3 && GEOS_VERSION_MINOR >= 12 )
    // Simplify shared chains once, leaving all wall and courtyard edges fixed.
    // Reject the simplification if it changes a face appreciably.
    if ( fitted.size() > 1 && std::none_of( fitted.cbegin(), fitted.cend(), []( const auto &g ) { return g.isMultipart(); } ) )
    {
      const auto coverage = QgsGeometry::collectGeometry( fitted );
      auto simpler = coverage.simplifyCoverageVW( std::min( 1.6 * cellSize, 0.65 ), true ).asGeometryCollection();
      bool faithful = simpler.size() == fitted.size();
      for ( int i = 0; faithful && i < fitted.size(); ++i )
        faithful = !simpler[i].isEmpty() && simpler[i].isGeosValid()
                   && simpler[i].intersection( fitted[i] ).area() >= 0.95 * std::max( simpler[i].area(), fitted[i].area() );
      if ( faithful )
        fitted.swap( simpler );
    }
#endif
    if ( !partial && !completePartition( footprint, fitted ) )
    {
      // Keep the original subdivision if removing corners broke coverage.
      if ( canceled() || !completePartition( footprint, noded ) )
        return false;
      fitted = noded;
    }
    outlines.fill( QgsGeometry() );
    for ( int i = 0; i < fitted.size(); ++i )
      outlines[owners[i]] = std::move( fitted[i] );
    return true;
  }

  // Only revisit partitions with repeated short turns. Long articulated
  // outlines and isolated short edges do not by themselves justify a refit.
  bool noisyPartition( const QVector<QgsGeometry> &outlines, double cellSize )
  {
    int jagged = 0;
    for ( const auto &outline : outlines )
      for ( const auto &part : polygons( outline ) )
        for ( const auto &ring : part.asPolygon() )
        {
          if ( ring.size() <= 10 )
            continue;
          int shortEdges = 0;
          for ( int i = 1; i < ring.size(); ++i )
            shortEdges += ring[i - 1].distance( ring[i] ) < 3.0 * cellSize;
          if ( shortEdges > 0 )
            ++jagged;
          if ( shortEdges >= 8 || jagged >= 3 )
            return true;
        }
    return false;
  }

  QVector<double> localHeights( const QgsGeometry &shape, const RoofCloud &cloud, const std::function<bool()> &canceled )
  {
    if ( shape.isEmpty() )
      return {};
    const auto bounds = shape.boundingBox();
    QgsGeos domain( shape.constGet() );
    domain.prepareGeometry();
    QVector<double> heights;
    for ( int i = 0; i < cloud.samples.size(); ++i )
    {
      if ( i % 4096 == 0 && canceled() )
        return {};
      const auto &p = cloud.samples[i].point;
      if ( bounds.contains( p.x(), p.y() ) && domain.intersects( &p ) )
        heights.append( p.z() );
    }
    std::sort( heights.begin(), heights.end() );
    return heights;
  }

  // A tiny disconnected patch may inherit the base of a much larger
  // sibling. Estimate it from local returns, independent of the parent.
  void fitDetachedPatch( double &height, QVector<QgsGeometry> &zones, int index,
                         const RoofCloud &cloud, const std::function<bool()> &canceled )
  {
    const auto &shape = zones[index];
    const auto heights = localHeights( shape, cloud, canceled );
    const int n = heights.size();
    if ( n < 12 || heights[7 * n / 8] - heights[n / 8] > 2.5
         || std::abs( heights[n / 2] - height ) < 2.0 )
      return;
    height = heights[n / 8];

    // Reuse two measured sides of a right-angled recess. Replace the noisy
    // return chain only if the other face owns that whole chain.
    for ( int j = 0; j < zones.size(); ++j )
    {
      if ( j == index || zones[j].intersection( shape ).length() < 0.65 * shape.length() )
        continue;
      const auto merged = zones[j].combine( shape );
      const auto ring = shape.asPolygon().value( 0 );
      const int count = ring.size() - 1;
      for ( int k = 0; k < count; ++k )
      {
        const auto &a = ring[( k + count - 1 ) % count], &b = ring[k], &c = ring[k + 1];
        const double u = a.distance( b ), v = b.distance( c );
        const double dot = ( a.x() - b.x() ) * ( c.x() - b.x() ) + ( a.y() - b.y() ) * ( c.y() - b.y() );
        if ( std::min( u, v ) < 3.0 * cloud.cellSize || std::abs( dot ) > 0.10 * u * v )
          continue;
        const QgsPointXY corner( a.x() + ( c.x() - b.x() ), a.y() + ( c.y() - b.y() ) );
        const auto panel = QgsGeometry::fromPolygonXY( { { a, b, c, corner, a } } );
        if ( !merged.contains( panel ) || panel.intersection( shape ).area() < 0.50 * std::max( shape.area(), panel.area() ) )
          continue;
        auto rest = merged.difference( panel );
        if ( rest.isEmpty() || !rest.isGeosValid() )
          continue;
        zones[index] = panel;
        zones[j] = std::move( rest );
        return;
      }
    }
  }

  // Merge detached slivers with a better supported neighbour. A tiny
  // fragment at ground level can also have part of its perimeter on a wall.
  void absorbFragments( QVector<QgsGeometry> &zones, const RoofCloud &cloud, const std::function<bool()> &canceled )
  {
    for ( int i = 0; i < zones.size(); ++i )
    {
      if ( !zones[i].isMultipart() )
        continue;
      auto pieces = polygons( zones[i] );
      if ( pieces.size() < 2 )
        continue;
      std::sort( pieces.begin(), pieces.end(), []( const auto &a, const auto &b ) { return a.area() > b.area(); } );
      auto samples = localHeights( pieces.first(), cloud, canceled );
      if ( samples.size() < 12 )
        continue;
      const double parent = samples[samples.size() / 2];
      for ( int k = pieces.size() - 1; k > 0 && !canceled(); --k )
      {
        const auto &piece = pieces[k];
        if ( piece.area() > 0.03 * pieces.first().area() || piece.area() > 90 * cloud.cellSize * cloud.cellSize )
          continue;
        for ( int j = 0; j < zones.size(); ++j )
        {
          const bool tiny = piece.area() < 25 * cloud.cellSize * cloud.cellSize;
          if ( j == i || zones[j].area() < 4.0 * piece.area()
               || zones[j].intersection( piece ).length() < ( tiny ? 0.40 : 0.65 ) * piece.length() )
            continue;
          const auto local = localHeights( piece, cloud, canceled );
          const auto adjacent = localHeights( piece.buffer( 4.0 * cloud.cellSize, 3 ).intersection( zones[j] ), cloud, canceled );
          if ( local.size() < 5 || adjacent.size() < 7 )
            continue;
          const double z = local[local.size() / 2], near = adjacent[adjacent.size() / 2];
          if ( !( tiny && z + 2.0 < std::min( near, parent ) ) && std::abs( z - near ) + 0.5 >= std::abs( z - parent ) )
            continue;
          const auto merged = zones[j].combine( piece );
          if ( merged.isEmpty() || !merged.isGeosValid() )
            continue;
          zones[j] = merged;
          pieces.removeAt( k );
          break;
        }
      }
      zones[i] = pieces.size() == 1 ? pieces.first() : QgsGeometry::collectGeometry( pieces );
    }
  }

  // Shared nodes get a single position, including T junctions. Never move
    // wall or courtyard nodes during projection, or rotate a distinctly oblique seam.
  void straightenSeams( QVector<QgsGeometry> &zones, const QgsGeometry &mask, double cellSize )
  {
    const auto walls = ringEdges( withoutCollinearCorners( mask.asPolygon().first() ) );
    if ( walls.isEmpty() )
      return;
    const auto axis = std::max_element( walls.cbegin(), walls.cend(), []( const auto &a, const auto &b ) {
      return a.length < b.length;
    } )->line;
    QHash<QgsPointXY, int> ids;
    QVector<QgsPointXY> points;
    QVector<QPair<int, int>> segments;
    const auto id = [&]( const QgsPointXY &p ) {
      auto it = ids.constFind( p );
      if ( it != ids.cend() )
        return it.value();
      ids.insert( p, points.size() );
      points.append( p );
      return int( points.size() - 1 );
    };
    for ( const auto &zone : std::as_const( zones ) )
      for ( const auto &part : polygons( zone ) )
        for ( const auto &ring : part.asPolygon() )
          for ( int j = 1; j < ring.size(); ++j )
            segments.append( { id( ring[j - 1] ), id( ring[j] ) } );

    const int n = points.size();
    QVector<bool> fixed( n );
    const auto boundary = QgsGeometry::fromMultiPolylineXY( mask.asPolygon() );
    for ( int i = 0; i < n; ++i )
      fixed[i] = boundary.distance( QgsGeometry::fromPointXY( points[i] ) ) <= 1e-7;

    const double reach = std::min( 0.90, 4.5 * cellSize );
    auto targets = points;
    for ( const auto &dir : { axis, FittedLine{ axis.center, -axis.y, axis.x } } )
    {
      QVector<int> parents( n );
      std::iota( parents.begin(), parents.end(), 0 );
      for ( const auto &edge : std::as_const( segments ) )
      {
        const int a = edge.first, b = edge.second;
        const double length = points[a].distance( points[b] );
        const double offset = std::abs( linePosition( dir, points[a] ) - linePosition( dir, points[b] ) );
        if ( length <= 1.4 * reach || ( offset <= 0.22 * length && offset <= 1.5 * reach ) )
          parents[rootOf( parents, a )] = rootOf( parents, b );
      }
      QVector<QVector<int>> chains( n );
      for ( int i = 0; i < n; ++i )
        chains[rootOf( parents, i )].append( i );
      for ( const auto &chain : std::as_const( chains ) )
      {
        if ( chain.size() < 2 )
          continue;
        double sum = 0.0;
        int anchors = 0;
        for ( int i : chain )
          if ( fixed[i] )
          {
            sum += linePosition( dir, points[i] );
            ++anchors;
          }
        if ( anchors > 1 )
          continue;
        if ( !anchors )
        {
          for ( int i : chain )
            sum += linePosition( dir, points[i] );
          sum /= chain.size();
        }
        if ( std::any_of( chain.cbegin(), chain.cend(), [&]( int i ) { return std::abs( sum - linePosition( dir, points[i] ) ) > reach; } ) )
          continue;
        for ( int i : chain )
        {
          const double shift = sum - linePosition( dir, points[i] );
          targets[i] = QgsPointXY( targets[i].x() + shift * dir.x, targets[i].y() + shift * dir.y );
        }
      }
    }
    // Two cuts meeting the same wall less than two samples apart can
    // leave a thin wedge. Join both ends only if the cuts run together.
    QVector<QHash<int, int>> folded( zones.size() );
    for ( int i = 0; i < zones.size(); ++i )
      for ( const auto &part : polygons( zones[i] ) )
      {
        const auto ring = part.asPolygon().first();
        const int count = ring.size() - 1;
        for ( int j = 0; j < count; ++j )
        {
          const int a = ids.value( ring[j] ), b = ids.value( ring[j + 1] );
          if ( !fixed[a] || !fixed[b] || points[a].distance( points[b] ) > 2 * cellSize )
            continue;
          const int c = ids.value( ring[( j + count - 1 ) % count] ), d = ids.value( ring[( j + 2 ) % count] );
          if ( fixed[c] || fixed[d] || targets[c].distance( targets[d] ) > 1.4 * reach
               || std::min( points[a].distance( points[c] ), points[b].distance( points[d] ) ) < 3.0 * reach )
            continue;
          // Both cuts must be in the interior of one exterior wall.
          if ( std::none_of( walls.cbegin(), walls.cend(), [&]( const auto &wall ) {
                 const auto interior = [&]( const auto &p ) {
                   const double t = linePosition( wall.line, p );
                   return t > 1e-7 && t < wall.length - 1e-7 && lineDistance( wall.line, p ) <= 1e-7;
                 };
                 return interior( points[a] ) && interior( points[b] );
               } ) )
            continue;
          targets[a] = targets[b] = QgsPointXY( ( points[a].x() + points[b].x() ) / 2, ( points[a].y() + points[b].y() ) / 2 );
          targets[c] = targets[d] = QgsPointXY( ( targets[c].x() + targets[d].x() ) / 2, ( targets[c].y() + targets[d].y() ) / 2 );
          folded[i].insert( a, c );
          folded[i].insert( b, d );
        }
      }

    // After projection a junction may lie on a returning edge. Collapse
    // the zero-width spur in every incident ring, including the third face.
    for ( const auto &zone : std::as_const( zones ) )
      for ( const auto &part : polygons( zone ) )
        for ( const auto &ring : part.asPolygon() )
        {
          const int count = ring.size() - 1;
          for ( int j = 0; j < count; ++j )
          {
            const int k = ids.value( ring[j] );
            if ( fixed[k] )
              continue;
            const auto &a = targets[ids.value( ring[( j + count - 1 ) % count] )];
            const auto &b = targets[ids.value( ring[j + 1] )];
            const double u = targets[k].distance( a ), v = targets[k].distance( b );
            if ( std::min( u, v ) > 1e-7 && std::abs( std::abs( u - v ) - a.distance( b ) ) < 1e-7 )
              targets[k] = u < v ? a : b;
          }
        }
    // Distinct junctions projected onto the same intersection must reuse
    // the exact same doubles before duplicate vertices are dropped.
    std::map<std::pair<qint64, qint64>, QgsPointXY> intersections;
    for ( auto &p : targets )
    {
      const auto key = std::make_pair( std::llround( p.x() * 1e8 ), std::llround( p.y() * 1e8 ) );
      p = intersections.emplace( key, p ).first->second;
    }
    auto trial = zones;
    for ( int i = 0; i < trial.size(); ++i )
    {
      trial[i].transformVertices( [&]( const QgsPoint &p ) {
        const int k = ids.value( QgsPointXY( p ) );
        return QgsPoint( targets[folded[i].value( k, k )] );
      } );
      trial[i].removeDuplicateNodes( 1e-7 );
      if ( trial[i].isEmpty() || !trial[i].isGeosValid()
           || trial[i].intersection( zones[i] ).area() < 0.86 * std::max( zones[i].area(), trial[i].area() ) )
        return;
    }
    if ( completePartition( mask, trial ) )
      zones.swap( trial );
  }

  // Flatten multipart faces for GEOS, then restore the original ownership.
  void simplifyPartition( QVector<QgsGeometry> &outlines, const QgsGeometry &mask,
                          const RoofCloud &cloud, const std::function<bool()> &canceled )
  {
    auto zones = outlines;
    absorbFragments( zones, cloud, canceled );
    if ( canceled() || !completePartition( mask, zones ) )
      return;
    outlines = zones;
#if GEOS_VERSION_MAJOR > 3 || ( GEOS_VERSION_MAJOR == 3 && GEOS_VERSION_MINOR >= 12 )
    QVector<QgsGeometry> parts;
    QVector<int> ends;
    for ( const auto &zone : std::as_const( zones ) )
    {
      parts += polygons( zone );
      ends.append( parts.size() );
    }
    const auto coverage = QgsGeometry::collectGeometry( parts );
    for ( double factor : { 6.0, 5.0, 4.0, 3.0, 2.0 } )
    {
      if ( canceled() )
        return;
      const auto simplified = coverage.simplifyCoverageVW( std::min( 1.20, factor * cloud.cellSize ), true ).asGeometryCollection();
      if ( simplified.size() != parts.size() )
        continue;
      QVector<QgsGeometry> trial;
      int from = 0;
      for ( int end : std::as_const( ends ) )
      {
        trial.append( end == from + 1 ? simplified[from] : QgsGeometry::collectGeometry( simplified.mid( from, end - from ) ) );
        from = end;
      }
      bool faithful = true;
      for ( int i = 0; faithful && i < zones.size(); ++i )
        faithful = trial[i].intersection( zones[i] ).area() >= 0.90 * std::max( trial[i].area(), zones[i].area() );
      if ( faithful && completePartition( mask, trial ) )
      {
        outlines.swap( trial );
        // Removing a folded chain can expose one more tip at its base.
        for ( int pass = 0; pass < 2; ++pass )
          tidyClippedOutlines( outlines, cloud.cellSize, true );
        straightenSeams( outlines, mask, cloud.cellSize );
        tidyClippedOutlines( outlines, cloud.cellSize, true );
        break;
      }
    }
#endif
  }

  bool faithfulPartition( const QgsGeometry &mask, const QVector<QgsGeometry> &original, const QVector<QgsGeometry> &fitted )
  {
    if ( !completePartition( mask, fitted ) )
      return false;
    // Count transferred area only once. Cap the combined effect of all
    // cleanup stages, even when each individual fit passed its local test.
    double moved = 0.0;
    for ( int i = 0; i < fitted.size(); ++i )
    {
      const auto common = fitted[i].intersection( original[i] );
      if ( common.isEmpty() || common.area() < 0.55 * std::max( original[i].area(), fitted[i].area() ) )
        return false;
      moved += original[i].area() - common.area();
    }
    if ( moved > 0.04 * mask.area() )
      return false;
#if GEOS_VERSION_MAJOR > 3 || ( GEOS_VERSION_MAJOR == 3 && GEOS_VERSION_MINOR >= 12 )
    QVector<QgsGeometry> parts;
    for ( const auto &outline : fitted )
      parts += polygons( outline );
    return QgsGeometry::collectGeometry( parts ).validateCoverage( 0.0 ) == Qgis::CoverageValidityResult::Valid;
#else
    return true;
#endif
  }

  // Estimate the local trend independently on each side of a simplified seam.
  // Omit junctions and use well-separated pairs so cell steps and small holes
  // cannot dominate the slope. Compare residuals after removing each side's bias.
  bool supportsDirection( const QgsGeometry &shape, const FittedLine &edge, double length,
                          const FittedLine &direction, double cellSize )
  {
    if ( shape.isEmpty() )
      return false;
    const FittedLine normal{ edge.center, -edge.y, edge.x };
    QVector<QgsPointXY> samples;
    for ( int j = 2; j <= 18; ++j )
    {
      const auto p = pointOnLine( edge, length * j / 20.0 );
      QgsPointXY q;
      int next = -1;
      const double d2 = shape.closestSegmentWithContext( p, q, next );
      if ( d2 >= 0 && d2 <= 25 * cellSize * cellSize )
        samples.append( q );
    }
    if ( samples.size() < 13 )
      return false;
    const auto median = []( QVector<double> &values ) {
      auto middle = values.begin() + values.size() / 2;
      std::nth_element( values.begin(), middle, values.end() );
      return *middle;
    };
    QVector<double> slopes;
    for ( int i = 0; i < samples.size(); ++i )
      for ( int j = i + 1; j < samples.size(); ++j )
      {
        const double span = linePosition( edge, samples[j] ) - linePosition( edge, samples[i] );
        if ( span >= 0.35 * length )
          slopes.append( ( linePosition( normal, samples[j] ) - linePosition( normal, samples[i] ) ) / span );
      }
    if ( slopes.size() < 12 )
      return false;
    const double slope = median( slopes );
    const double scale = std::hypot( 1.0, slope );
    const FittedLine measured{ edge.center, ( edge.x + slope * normal.x ) / scale, ( edge.y + slope * normal.y ) / scale };
    if ( std::abs( measured.x * direction.y - measured.y * direction.x ) > 0.087156 ) // 5 degrees
      return false;
    const auto residual = [&]( const FittedLine &line ) {
      QVector<double> offsets;
      const FittedLine across{ edge.center, -line.y, line.x };
      for ( const auto &q : std::as_const( samples ) )
        offsets.append( linePosition( across, q ) );
      const double bias = median( offsets );
      for ( double &d : offsets )
        d = std::abs( d - bias );
      return median( offsets );
    };
    const double error = residual( measured );
    return error <= cellSize && residual( direction ) <= error + 0.55 * cellSize;
  }

  // Fit only shared segments. A single coordinate map keeps all copies of a
  // junction identical, including the third face at a T junction.
  void refineSeamDirections( QVector<QgsGeometry> &zones, const QVector<QgsGeometry> &original, const QgsGeometry &mask,
                             const QVector<QgsGeometry> &support, double cellSize,
                             const std::function<bool()> &canceled )
  {
    const auto walls = ringEdges( withoutCollinearCorners( mask.asPolygon().first() ) );
    if ( walls.isEmpty() || zones.size() < 2 || cellSize <= 0 )
      return;
    const auto axis = std::max_element( walls.cbegin(), walls.cend(), []( const auto &a, const auto &b ) {
      return a.length < b.length;
    } )->line;
    const auto boundary = QgsGeometry::fromMultiPolylineXY( mask.asPolygon() );
    QHash<QgsPointXY, int> ids;
    QVector<QgsPointXY> points;
    QVector<bool> fixed;
    const auto id = [&]( const QgsPointXY &p ) {
      if ( !ids.contains( p ) )
      {
        ids.insert( p, points.size() );
        points.append( p );
        fixed.append( boundary.distance( QgsGeometry::fromPointXY( p ) ) <= 1e-7 );
      }
      return ids.value( p );
    };
    struct Constraint
    {
      int a, b;
      double nx, ny, offset = 0.0;
    };
    QVector<Constraint> constraints;
    std::map<std::pair<int, int>, int> owners;
    bool changed = false;
    for ( int i = 0; i < zones.size(); ++i )
      for ( const auto &part : polygons( zones[i] ) )
        for ( const auto &ring : part.asPolygon() )
          for ( int j = 1; j < ring.size(); ++j )
          {
            if ( canceled() )
              return;
            const int a = id( ring[j - 1] ), b = id( ring[j] );
            if ( a == b || ( fixed[a] && fixed[b] ) )
              continue;
            const auto owner = owners.emplace( std::minmax( a, b ), i );
            if ( owner.second || owner.first->second == i )
              continue;
            const double length = points[a].distance( points[b] );
            // Keep sub-resolution links rigid. Projecting just their direction
            // could swap their endpoints and turn a corner inside out.
            if ( length < 3 * cellSize )
            {
              constraints.append( { a, b, 1, 0, points[b].x() - points[a].x() } );
              constraints.append( { a, b, 0, 1, points[b].y() - points[a].y() } );
              continue;
            }
            const FittedLine edge{ points[a], ( points[b].x() - points[a].x() ) / length,
                                   ( points[b].y() - points[a].y() ) / length };
            const auto deviation = [&]( const FittedLine &line ) { return std::abs( edge.x * line.y - edge.y * line.x ); };
            auto guide = deviation( axis ) < 0.707107 ? axis : FittedLine{ axis.center, -axis.y, axis.x };
            const double axisDeviation = deviation( guide );
            // A substantial nearby wall can explain a genuine skew (e.g. a
            // trapezoidal footprint). Require overlap along the wall as well.
            if ( axisDeviation > 0.087156 )
            {
              const auto mid = pointOnLine( edge, length / 2 );
              for ( const auto &wall : walls )
              {
                const double t = linePosition( wall.line, mid );
                if ( wall.length >= 0.6 * length && t >= 0 && t <= wall.length
                     && lineDistance( wall.line, mid ) < 0.6 * length && deviation( wall.line ) < 0.052336
                     && deviation( wall.line ) < deviation( guide ) )
                  guide = wall.line;
              }
            }
            const double delta = deviation( guide );
            if ( length >= 8 * cellSize && delta > 1e-7 && delta <= 0.207912 // 12 degrees
                 && delta * length <= 5 * cellSize
                 && supportsDirection( support[i], edge, length, guide, cellSize )
                 && supportsDirection( support[owner.first->second], edge, length, guide, cellSize ) )
            {
              constraints.append( { a, b, -guide.y, guide.x } );
              changed = true;
            }
            else if ( delta < 1e-7 || axisDeviation > 0.207912 || length < 8 * cellSize )
              constraints.append( { a, b, -edge.y, edge.x } );
          }
    if ( !changed )
      return;

    // Project each endpoint pair onto its common direction, sharing the
    // displacement unless one end is anchored to the footprint.
    auto targets = points;
    for ( int pass = 0; pass < 80; ++pass )
    {
      double maximum = 0;
      for ( const auto &c : std::as_const( constraints ) )
      {
        auto &a = targets[c.a];
        auto &b = targets[c.b];
        const double error = ( b.x() - a.x() ) * c.nx + ( b.y() - a.y() ) * c.ny - c.offset;
        maximum = std::max( maximum, std::abs( error ) );
        const double d = fixed[c.a] || fixed[c.b] ? error : error / 2;
        if ( !fixed[c.a] )
          a = QgsPointXY( a.x() + d * c.nx, a.y() + d * c.ny );
        if ( !fixed[c.b] )
          b = QgsPointXY( b.x() - d * c.nx, b.y() - d * c.ny );
      }
      if ( maximum < 1e-8 )
        break;
      if ( pass == 79 || canceled() )
        return;
    }
    for ( int i = 0; i < points.size(); ++i )
      if ( points[i].distance( targets[i] ) > std::min( 0.75, 3.5 * cellSize ) )
        return;
    auto trial = zones;
    for ( int i = 0; i < trial.size(); ++i )
    {
      trial[i].transformVertices( [&]( const QgsPoint &p ) { return QgsPoint( targets[ids.value( QgsPointXY( p ) )] ); } );
      if ( !trial[i].isGeosValid() || trial[i].intersection( zones[i] ).area() < 0.92 * std::max( trial[i].area(), zones[i].area() ) )
        return;
    }
    if ( faithfulPartition( mask, original, trial ) )
      zones.swap( trial );
  }

  struct SeamStep
  {
    double split, first, last;
  };

  // Sample both original contours on the same set of perpendicular sections.
  // A real step has two sustained levels on BOTH faces. A continuous slope
  // should fit a free straight line better, even when it is almost diagonal.
  std::optional<SeamStep> measuredStep( const QgsGeometry &a, const QgsGeometry &b, const FittedLine &axis,
                                       double start, double end, double rise, double cellSize )
  {
    constexpr int count = 64;
    const double spacing = ( end - start ) / count;
    const FittedLine normal{ axis.center, -axis.y, axis.x };
    const auto sample = [&]( const QgsGeometry &shape, bool above ) {
      std::array<double, count> values;
      values.fill( std::numeric_limits<double>::quiet_NaN() );
      for ( const auto &part : polygons( shape ) )
      {
        // Interior speckle holes cannot support a new outline.
        const auto rings = part.asPolygon();
        if ( rings.isEmpty() )
          continue;
        const auto &ring = rings.first();
        for ( int j = 1; j < ring.size(); ++j )
        {
          const double u = linePosition( axis, ring[j - 1] ), v = linePosition( axis, ring[j] );
          if ( std::abs( v - u ) < 1e-9 || std::max( u, v ) < start || std::min( u, v ) > end )
            continue;
          const double h = linePosition( normal, ring[j - 1] ), k = linePosition( normal, ring[j] );
          for ( int i = 0; i < count; ++i )
          {
            const double x = start + ( i + 0.5 ) * spacing;
            const double t = ( x - u ) / ( v - u );
            if ( t < 0 || t > 1 )
              continue;
            const double y = h + t * ( k - h );
            // Use facing envelopes, not the crossing nearest the old
            // diagonal. A notch can cross a section several times.
            if ( y < std::min( 0.0, rise ) - 3 * cellSize || y > std::max( 0.0, rise ) + 3 * cellSize )
              continue;
            if ( !std::isfinite( values[i] ) || ( above ? y < values[i] : y > values[i] ) )
              values[i] = y;
          }
        }
      }
      return values;
    };
    const auto left = sample( a, true ), right = sample( b, false );
    struct Profile
    {
      double n = 0, x = 0, y = 0, xx = 0, xy = 0, yy = 0;
      void add( double u, double v )
      {
        ++n;
        x += u;
        y += v;
        xx += u * u;
        xy += u * v;
        yy += v * v;
      }
      double scatter() const { return yy - y * y / n; }
    };
    Profile all;
    Profile sideA, sideB;
    std::array<bool, count> valid{};
    for ( int i = 0; i < count; ++i )
    {
      const double y = ( left[i] + right[i] ) / 2;
      if ( !std::isfinite( y ) || std::abs( left[i] - right[i] ) > 4 * cellSize )
        continue;
      valid[i] = true;
      all.add( i, y );
      sideA.add( i, left[i] );
      sideB.add( i, right[i] );
    }
    if ( all.n < 0.75 * count )
      return {};
    const auto linearError = []( const Profile &p ) {
      const double covariance = p.xy - p.x * p.y / p.n;
      return p.scatter() - covariance * covariance / ( p.xx - p.x * p.x / p.n );
    };
    double best = std::min( 0.40 * linearError( all ), all.n * cellSize * cellSize );
    std::optional<SeamStep> step;
    for ( int cut = count / 6; cut <= count - count / 6; ++cut )
    {
      if ( std::min( cut, count - cut ) * spacing < 4 * cellSize )
        continue;
      Profile first, last, a1, a2, b1, b2;
      for ( int i = 0; i < count; ++i )
        if ( valid[i] )
        {
          ( i < cut ? first : last ).add( i, ( left[i] + right[i] ) / 2 );
          ( i < cut ? a1 : a2 ).add( i, left[i] );
          ( i < cut ? b1 : b2 ).add( i, right[i] );
        }
      if ( first.n < 0.7 * cut || last.n < 0.7 * ( count - cut ) )
        continue;
      const double h = first.y / first.n, k = last.y / last.n;
      const double error = first.scatter() + last.scatter();
      if ( error >= best || ( k - h ) * rise <= 0 || std::abs( k - h ) < 4 * cellSize
           || a1.scatter() + a2.scatter() >= linearError( sideA ) || b1.scatter() + b2.scatter() >= linearError( sideB )
           || std::max( std::abs( h ), std::abs( k - rise ) ) > 3 * cellSize )
        continue;
      best = error;
      int lo = cut, hi = cut;
      while ( lo > 0 && !valid[lo - 1] )
        --lo;
      while ( hi < count && !valid[hi] )
        ++hi;
      step = SeamStep{ start + ( lo + hi ) * 0.5 * spacing, h, k };
    }
    return step;
  }

  struct SeamFit
  {
    bool oblique = false;
    bool restored = false;
  };

  // Rebuild a lost step after simplification, once per shared edge. Use the
  // adjoining runs to locate the junctions and carry edits into every ring.
  void restoreSeamSteps( QVector<QgsGeometry> &zones, const QVector<QgsGeometry> &original, const QgsGeometry &mask,
                         const QVector<QgsGeometry> &support, double cellSize, const std::function<bool()> &canceled, SeamFit &fit )
  {
    const auto walls = ringEdges( withoutCollinearCorners( mask.asPolygon().first() ) );
    if ( walls.isEmpty() || cellSize <= 0 || std::any_of( zones.cbegin(), zones.cend(), []( const auto &g ) { return g.isEmpty(); } ) )
      return;
    const auto main = std::max_element( walls.cbegin(), walls.cend(), []( const auto &a, const auto &b ) {
      return a.length < b.length;
    } )->line;
    const auto boundary = QgsGeometry::fromMultiPolylineXY( mask.asPolygon() );
    const auto anchored = [&]( const QgsPointXY &p ) { return boundary.distance( QgsGeometry::fromPointXY( p ) ) <= 1e-7; };
    using Edge = QPair<QgsPointXY, QgsPointXY>;
    QHash<Edge, int> owners;
    QHash<QgsPointXY, QgsPolylineXY> neighbors;
    QVector<Edge> seams;
    for ( int i = 0; i < zones.size(); ++i )
      for ( const auto &part : polygons( zones[i] ) )
      {
        const auto rings = part.asPolygon();
        for ( int r = 0; r < rings.size(); ++r )
        {
          const auto &ring = rings[r];
          const auto edges = ringEdges( ring );
          if ( edges.isEmpty() )
            continue;
          const bool above = ( edges.first().outside > 0 ) == ( r == 0 );
          for ( int j = 1; j < ring.size(); ++j )
          {
            // Traverse each ring with its face on the left, regardless of
            // input winding. The adjacent face will traverse it in reverse.
            const auto &a = ring[above ? j - 1 : j], &b = ring[above ? j : j - 1];
            if ( owners.contains( { b, a } ) )
              seams.append( { a, b } );
            else
            {
              neighbors[a].append( b );
              neighbors[b].append( a );
            }
            owners.insert( { a, b }, i );
          }
        }
      }
    QSet<QgsPointXY> edited;
    for ( const auto &seam : std::as_const( seams ) )
    {
      if ( canceled() )
        return;
      const auto &a = seam.first, &b = seam.second;
      const double along = linePosition( main, b ) - linePosition( main, a );
      const double across = main.x * ( b.y() - a.y() ) - main.y * ( b.x() - a.x() );
      FittedLine axis = std::abs( along ) >= std::abs( across ) ? FittedLine{ a, main.x, main.y } : FittedLine{ a, -main.y, main.x };
      if ( linePosition( axis, b ) < 0 )
      {
        axis.x = -axis.x;
        axis.y = -axis.y;
      }
      const FittedLine normal{ a, -axis.y, axis.x };
      const double length = linePosition( axis, b ), rise = linePosition( normal, b );
      if ( length < 9 * cellSize || std::abs( rise ) < 4 * cellSize || std::abs( rise ) < 0.20 * length
           || anchored( a ) || anchored( b ) || edited.contains( a ) || edited.contains( b ) )
        continue;
      const int one = owners.value( seam ), two = owners.value( { b, a } );
      if ( one == two || support[one].isEmpty() || support[two].isEmpty() )
        continue;
      fit.oblique = true;

      // A diagonal shortcut can also pull a T junction into the middle of
      // the first plateau. Extend to the side edge, never past the next node.
      QHash<QgsPointXY, QgsPointXY> moves;
      QSet<QgsPointXY> removed;
      const auto point = [&]( double x, double y ) { return pointOnLine( FittedLine{ pointOnLine( axis, x ), normal.x, normal.y }, y ); };
      const auto endPosition = [&]( const QgsPointXY &p, const QgsPointXY &other, int sign ) {
        const double x = linePosition( axis, p ), y = linePosition( normal, p );
        if ( neighbors.value( p ).size() != 3 )
          return x;
        for ( const auto &q : neighbors.value( p ) )
        {
          const double dx = linePosition( axis, q ) - x, dy = linePosition( normal, q ) - y;
          if ( q == other || sign * dx <= 0 || std::abs( dx ) > 0.85 * std::abs( dy ) || std::abs( dx ) > 0.5 * length )
            continue;
          const double side = x + dx;
          const auto adjacent = neighbors.value( q );
          // Simplification may pull a T junction well into the step. Only
          // extend farther if a sustained run beyond q confirms the side
          // direction (within five degrees). Keep genuine diagonal hips.
          if ( std::abs( dx ) > 0.65 * std::abs( dy ) || std::abs( dx ) > 0.4 * length )
          {
            const auto continuesSide = [&]( const QgsPointXY &r ) {
              const double run = linePosition( normal, r ) - linePosition( normal, q );
              return run * dy > 0 && std::abs( run ) >= 4 * cellSize
                     && std::abs( linePosition( axis, r ) - side ) <= 0.08749 * std::abs( run );
            };
            if ( std::none_of( adjacent.cbegin(), adjacent.cend(), continuesSide ) )
              continue;
          }
          // A shallow kink in the continuation may now be redundant.
          for ( const auto &r : adjacent )
          {
            const auto links = neighbors.value( r );
            if ( r == p || links.size() != 2 || anchored( r ) || anchored( q ) )
              continue;
            const auto &s = links.first() == q ? links.last() : links.first();
            const double end = linePosition( axis, s );
            if ( ( linePosition( normal, r ) - linePosition( normal, q ) ) * dy <= 0
                 || ( linePosition( normal, s ) - linePosition( normal, r ) ) * dy <= 0
                 || std::abs( end - side ) > 2.5 * cellSize || std::abs( linePosition( axis, r ) - end ) > 3 * cellSize
                 || std::abs( end - x ) > 0.45 * length )
              continue;
            moves.insert( q, point( end, linePosition( normal, q ) ) );
            removed.insert( r );
            return end;
          }
          return side;
        }
        return x;
      };
      double start = endPosition( a, b, -1 ), end = endPosition( b, a, 1 );
      auto step = measuredStep( support[one], support[two], axis, start, end, rise, cellSize );
      // A neighboring run may continue past the supported part of the
      // seam. Recheck the actual shared interval without moving its ends
      // along the axis or retaining any edits from the rejected extension.
      if ( !step && ( start < -cellSize || end > length + cellSize ) )
      {
        moves.clear();
        removed.clear();
        start = 0.0;
        end = length;
        step = measuredStep( support[one], support[two], axis, start, end, rise, cellSize );
      }
      if ( !step )
        continue;
      const auto join = [&]( const QgsPointXY &p, double x, double &y ) {
        // Keep the continuation parallel without pushing the neighboring
        // seam more than two cells away from its previous position.
        const double base = linePosition( normal, p );
        const auto links = neighbors.value( p );
        for ( const auto &q : links )
          if ( std::abs( linePosition( normal, q ) - base ) < 1e-7 )
          {
            const double limit = anchored( q ) ? 0 : 2 * cellSize;
            y = base + std::clamp( y - base, -limit, limit );
          }
        // Slide a crossing along a continuous side instead of bending it.
        if ( links.size() == 4 )
        {
          QgsPolylineXY sides;
          for ( const auto &q : links )
            if ( q != a && q != b && std::abs( linePosition( normal, q ) - base ) > 1e-7 )
              sides.append( q );
          if ( sides.size() == 2 )
          {
            const double u = linePosition( normal, sides[0] ), v = linePosition( normal, sides[1] );
            if ( ( u - y ) * ( v - y ) < 0 )
            {
              const double dx = linePosition( axis, sides[1] ) - linePosition( axis, sides[0] );
              const double at = linePosition( axis, sides[0] ) + dx * ( y - u ) / ( v - u );
              if ( std::abs( at - x ) <= cellSize )
                x = at;
            }
          }
        }
        moves.insert( p, point( x, y ) );
        for ( const auto &q : links )
          if ( std::abs( linePosition( normal, q ) - base ) < 1e-7 && !anchored( q ) )
            moves.insert( q, point( linePosition( axis, q ), y ) );
      };
      join( a, start, step->first );
      join( b, end, step->last );
      if ( std::any_of( moves.keyBegin(), moves.keyEnd(), [&]( const QgsPointXY &p ) { return edited.contains( p ); } )
           || std::any_of( removed.cbegin(), removed.cend(), [&]( const QgsPointXY &p ) { return edited.contains( p ); } ) )
        continue;
      const auto c = point( step->split, step->first ), d = point( step->split, step->last );
      auto trial = zones;
      int inserted = 0;
      for ( int i = 0; i < trial.size(); ++i )
      {
        const bool multi = zones[i].isMultipart();
        auto parts = multi ? zones[i].asMultiPolygon() : QgsMultiPolygonXY{ zones[i].asPolygon() };
        for ( auto &part : parts )
          for ( auto &ring : part )
          {
            QgsPolylineXY path;
            for ( int j = 1; j < ring.size(); ++j )
            {
              const auto &u = ring[j - 1], &v = ring[j];
              if ( !removed.contains( u ) )
                path.append( moves.value( u, u ) );
              if ( ( u == a && v == b ) || ( u == b && v == a ) )
              {
                path.append( u == a ? c : d );
                path.append( u == a ? d : c );
                ++inserted;
              }
            }
            if ( path.size() < 3 )
              return;
            path.append( path.first() );
            ring.swap( path );
          }
        trial[i] = multi ? QgsGeometry::fromMultiPolygonXY( parts ) : QgsGeometry::fromPolygonXY( parts.first() );
      }
      if ( inserted != 2 || canceled() || !faithfulPartition( mask, original, trial ) )
        continue;
      const auto improves = [&]( int i ) {
        const auto before = zones[i].symDifference( support[i] ), after = trial[i].symDifference( support[i] );
        return !before.isNull() && !after.isNull() && after.area() < before.area();
      };
      if ( !improves( one ) || !improves( two ) )
        continue;
      zones.swap( trial );
      fit.restored = true;
      edited.unite( removed );
      for ( auto it = moves.cbegin(); it != moves.cend(); ++it )
        edited.insert( it.key() );
    }
  }

  // Establish ownership before fitting any straight lines. Clipping and
  // noding with the original walls keeps courtyards outside the subdivision.
  void partitionObservedRoof( QVector<RegionCandidate> &candidates, const QVector<QgsGeometry> &components,
                              const QSet<int> &insets, const QVector<SurfaceGroup> &groups,
                              double cellSize, const std::function<bool()> &canceled )
  {
    QSet<int> frustum;
    for ( const auto &group : groups )
      if ( group.frustumTop >= 0 || !group.frustumOutline.isEmpty() )
        frustum.insert( group.id );
    for ( int component = 0; component < components.size(); ++component )
    {
      if ( canceled() )
        return;
      if ( insets.contains( component ) )
        continue;
      const auto &mask = components[component];
      QVector<std::pair<double, int>> order;
      for ( int i = 0; i < candidates.size(); ++i )
      {
        const auto &c = candidates[i];
        if ( c.component != component )
          continue;
        if ( frustum.contains( c.groupId ) )
        {
          order.clear();
          break;
        }
        order.append( { c.region.geometry.removeInteriorRings().area(), i } );
      }
      if ( order.size() < 2 )
        continue;
      std::sort( order.begin(), order.end() );
      QVector<QgsGeometry> zones;
      for ( const auto &entry : std::as_const( order ) )
        zones.append( candidates[entry.second].region.geometry );
      if ( !fitSharedOutlines( mask, zones, cellSize, false, canceled ) )
        continue;
      bool usable = true;
      for ( int i = 0; i < zones.size(); ++i )
      {
        const auto &observed = candidates[order[i].second].region.geometry;
        if ( zones[i].isEmpty() || zones[i].intersection( observed ).area() < 0.5 * std::min( observed.area(), zones[i].area() ) )
        {
          usable = false;
          break;
        }
      }
      if ( usable )
        for ( int i = 0; i < zones.size(); ++i )
          candidates[order[i].second].territory = zones[i];
    }
  }

  // A cut along the eaves can detach a narrow strip from its owner. Transfer
  // only unsupported fragments with a single unambiguous neighbour.
  void absorbWallFragments( QVector<QgsGeometry> &zones, const QgsGeometry &mask, const QVector<QgsGeometry> &support,
                            double cellSize, const std::function<bool()> &canceled )
  {
    for ( int i = 0; i < zones.size() && !canceled(); ++i )
    {
      if ( !zones[i].isMultipart() || support[i].isEmpty() )
        continue;
      for ( const auto &part : polygons( zones[i] ) )
      {
        const double area = part.area();
        if ( area > std::min( 0.01 * zones[i].area(), 4.0 * cellSize * cellSize )
             || 2.0 * area > cellSize * part.length() )
          continue;
        const auto overlap = part.intersection( support[i] );
        if ( overlap.isNull() || overlap.area() > 0.5 * area )
          continue;
        int neighbor = -1;
        double contact = 0.0;
        for ( int j = 0; j < zones.size(); ++j )
        {
          if ( i == j || !part.boundingBox().intersects( zones[j].boundingBox() ) )
            continue;
          const double length = part.intersection( zones[j] ).length();
          if ( length <= 0.0 )
            continue;
          if ( neighbor >= 0 )
          {
            neighbor = -1;
            break;
          }
          neighbor = j;
          contact = length;
        }
        // A substantial free edge must lie on a wall of this full partition.
        if ( neighbor < 0 || contact < 0.4 * part.length() || contact > 0.8 * part.length() )
          continue;
        auto trial = zones;
        trial[i] = zones[i].difference( part );
        trial[neighbor] = zones[neighbor].combine( part );
        if ( faithfulPartition( mask, zones, trial ) )
          zones.swap( trial );
      }
    }
  }

  // Projection can leave a third face running up and back along a shared
  // edge, only a few ulps wide. Remove its tip and node the longer edge of
  // the opposite face at the actual junction, preserving both neighbours.
  void collapseFoldedSeams( QVector<QgsGeometry> &zones, const QgsGeometry &mask, const std::function<bool()> &canceled )
  {
    constexpr double epsilon = 1e-7;
    for ( int i = 0; i < zones.size() && !canceled(); ++i )
    {
      int offset = 0;
      bool repaired = false;
      for ( const auto &part : polygons( zones[i] ) )
        for ( const auto &ring : part.asPolygon() )
        {
          const int n = ring.size() - 1;
          for ( int k = 0; !repaired && n >= 4 && k < n; ++k )
          {
            const auto &tip = ring[k];
            auto a = ring[( k + n - 1 ) % n], b = ring[k + 1];
            if ( tip.sqrDist( a ) > tip.sqrDist( b ) )
              std::swap( a, b );
            const double dx = b.x() - tip.x(), dy = b.y() - tip.y();
            const double x = a.x() - tip.x(), y = a.y() - tip.y();
            if ( x * dx + y * dy <= 0.0 || std::abs( x * dy - y * dx ) > epsilon * std::hypot( dx, dy ) )
              continue;
            for ( int j = 0; j < zones.size() && !repaired; ++j )
            {
              if ( j == i || !zones[j].boundingBox().contains( tip ) )
                continue;
              int at = -1;
              QgsPointXY nearest;
              const QgsPointXY mid( tip.x() + dx / 2, tip.y() + dy / 2 );
              const double distance2 = zones[j].closestSegmentWithContext( mid, nearest, at, nullptr, 0.0 );
              if ( at < 1 || distance2 < 0 || distance2 > epsilon * epsilon )
                continue;
              const QgsPointXY u( zones[j].vertexAt( at - 1 ) ), w( zones[j].vertexAt( at ) );
              if ( !( ( u == tip && w == b ) || ( u == b && w == tip ) ) )
                continue;
              auto trial = zones;
              if ( trial[i].deleteVertex( offset + k ) && trial[j].insertVertex( a.x(), a.y(), at )
                   && faithfulPartition( mask, zones, trial ) )
              {
                zones.swap( trial );
                repaired = true;
              }
            }
          }
          offset += ring.size();
        }
    }
  }

  QVector<RoofRegions::Region> fitDrawingRegions( const QgsGeometry &footprint, const RoofCloud &cloud,
                                                 const QVector<Surface> &surfaces, QVector<SurfaceGroup> &groups,
                                                 const std::function<bool()> &canceled, RoofRegions::Diagnostics *diagnostics,
                                                 SeamFit &fit )
  {
    const auto components = polygons( footprint );
    QSet<int> insets;
    auto candidates = groupCandidates( groups, surfaces, footprint, components, cloud.cellSize, insets, canceled );
    if ( !candidates.isEmpty() )
    {
      decomposeOverlappingRegions( candidates, groups, surfaces, footprint, components, insets, cloud.cellSize, canceled );
      partitionObservedRoof( candidates, components, insets, groups, cloud.cellSize, canceled );
      if ( canceled() )
        return {};
      const OcclusionEvidence evidence( cloud, canceled );
      alignRegionBoundaries( candidates, components, cloud.cellSize, canceled, &evidence );
      matchEnclosedSeams( candidates, components, cloud.cellSize, canceled );
    }
    if ( canceled() )
      return {};

    QSet<int> exportedFrustumTops, frustumSides, frustumSeams;
    for ( const auto &group : std::as_const( groups ) )
      if ( !group.frustumOutline.isEmpty() && std::any_of( candidates.cbegin(), candidates.cend(), [&]( const auto &candidate ) {
        return candidate.groupId == group.id && !candidate.region.geometry.isEmpty();
      } ) )
        exportedFrustumTops.insert( group.id );
    for ( const auto &group : std::as_const( groups ) )
    {
      if ( exportedFrustumTops.contains( group.frustumTop ) )
      {
        frustumSides.insert( group.id );
        continue;
      }
      if ( diagnostics )
      {
        const bool frustum = exportedFrustumTops.contains( group.id );
        if ( frustum )
          frustumSeams.unite( group.frustumSeams );
        diagnostics->planeGroups.append( frustum ? group.frustumOutline : group.shape );
        if ( group.contained )
          diagnostics->containedGroups.append( group.shape );
      }
    }
    if ( diagnostics && !frustumSeams.isEmpty() )
    {
      QVector<QgsGeometry> separate;
      for ( int i = 0; i < diagnostics->separateConnections.size(); ++i )
      {
        auto &destination = frustumSeams.contains( i ) ? diagnostics->contourConnections : separate;
        destination.append( std::move( diagnostics->separateConnections[i] ) );
      }
      diagnostics->separateConnections = std::move( separate );
    }
    QHash<int, QgsGeometry> groupShapes;
    for ( const auto &group : std::as_const( groups ) )
      groupShapes.insert( group.id, group.shape );
    QVector<RoofRegions::Region> result;
    for ( int component = 0; component < components.size(); ++component )
    {
      QVector<std::pair<double, RegionCandidate *>> faces;
      bool frustumOnly = true;
      for ( auto &candidate : candidates )
      {
        if ( candidate.component != component || frustumSides.contains( candidate.groupId ) )
          continue;
        frustumOnly &= exportedFrustumTops.contains( candidate.groupId );
        faces.append( { candidate.region.geometry.removeInteriorRings().area(), &candidate } );
      }
      if ( faces.isEmpty() )
        continue;
      const auto &mask = components[component];
      std::stable_sort( faces.begin(), faces.end(), []( const auto &a, const auto &b ) {
        return a.first < b.first;
      } );
      QVector<QgsGeometry> outlines;
      for ( const auto &face : std::as_const( faces ) )
        outlines.append( face.second->region.geometry );
      // Only explicitly inset surfaces can leave the surrounding roof to the
      // base model. Ordinary partitions must cover the complete footprint.
      const bool insetOnly = frustumOnly || insets.contains( component ) || ( faces.size() == 1 && faces.first().first < 0.50 * mask.area() );
      QVector<QgsGeometry> territories;
      if ( !insetOnly && std::all_of( faces.cbegin(), faces.cend(), []( const auto &f ) { return !f.second->territory.isEmpty(); } ) )
        for ( const auto &face : std::as_const( faces ) )
          territories.append( face.second->territory );
      const auto refine = [&]( QVector<QgsGeometry> &zones, SeamFit &details, QVector<double> &levels ) {
        const auto original = zones;
        if ( !insetOnly && std::none_of( zones.cbegin(), zones.cend(), []( const auto &g ) { return g.isEmpty(); } )
             && noisyPartition( zones, cloud.cellSize ) )
        {
          for ( int i = 0; i < faces.size(); ++i )
          {
            const auto &face = faces[i];
            if ( zones[i].constGet()->nCoordinates() > 32 && face.first < 0.01 * mask.area()
                 && std::any_of( faces.cbegin(), faces.cend(), [&]( const auto &other ) {
                      return other.second->groupId == face.second->groupId && other.first > 10 * face.first;
                    } ) )
              fitDetachedPatch( levels[i], zones, i, cloud, canceled );
          }
          simplifyPartition( zones, mask, cloud, canceled );
          if ( !faithfulPartition( mask, original, zones ) )
            zones = original;
        }
        if ( !insetOnly && zones.size() > 1 && !canceled() )
        {
          QVector<QgsGeometry> support;
          for ( const auto &face : std::as_const( faces ) )
            support.append( groupShapes.value( face.second->groupId ) );
          if ( !territories.isEmpty() )
            absorbWallFragments( zones, mask, support, cloud.cellSize, canceled );
          refineSeamDirections( zones, original, mask, support, cloud.cellSize, canceled );
          restoreSeamSteps( zones, original, mask, support, cloud.cellSize, canceled, details );
          if ( !territories.isEmpty() && !canceled()
               && std::none_of( zones.cbegin(), zones.cend(), []( const auto &g ) { return g.isEmpty(); } ) )
          {
            collapseFoldedSeams( zones, mask, canceled );
            auto simplified = zones;
            tidyClippedOutlines( simplified, cloud.cellSize, false, 0.5 * cloud.cellSize );
            const bool unchanged = std::equal( zones.cbegin(), zones.cend(), simplified.cbegin(),
                                               []( const auto &a, const auto &b ) { return a.constGet() == b.constGet(); } );
            if ( !unchanged && faithfulPartition( mask, zones, simplified ) )
              zones.swap( simplified );
          }
        }
      };

      // Keep the full subdivision as the reference. A second assignment
      // along the same fitted lines can avoid islands or short zigzags at
      // junctions. Compare complete partitions, never individual polygons.
      const auto cost = [&]( const QVector<QgsGeometry> &zones ) {
        double loss = 0.0;
        for ( int i = 0; i < zones.size(); ++i )
        {
          const auto &zone = zones[i];
          if ( zone.isEmpty() || canceled() )
            return std::numeric_limits<double>::infinity();
          const auto common = zone.intersection( territories[i] );
          if ( common.isEmpty() || common.area() < 0.5 * std::max( zone.area(), territories[i].area() ) )
            return std::numeric_limits<double>::infinity();
          loss += territories[i].area() - common.area();
          loss += cloud.cellSize * ( 0.5 * zone.length() + 4.0 * cloud.cellSize * zone.constGet()->nCoordinates() );
        }
        return loss;
      };
      QVector<double> heights;
      for ( const auto &face : std::as_const( faces ) )
        heights.append( face.second->region.height );
      QVector<double> selectedHeights = heights;
      QVector<QgsGeometry> selected;
      SeamFit chosen;
      double best = std::numeric_limits<double>::infinity();
      const auto vertexCount = []( const QVector<QgsGeometry> &zones ) {
        int count = 0;
        for ( const auto &zone : zones )
          count += zone.constGet()->nCoordinates();
        return count;
      };
      const auto consider = [&]( QVector<QgsGeometry> zones, bool projected = false ) {
        if ( canceled() )
          return;
        SeamFit details;
        auto levels = heights;
        refine( zones, details, levels );
        const double score = territories.isEmpty() ? 0.0 : cost( zones );
        if ( !std::isfinite( score ) )
          return;
        if ( !selected.isEmpty() )
        {
          // Resolve small differences in overlap in favour of the aligned
          // network when it removes many bends. Keep genuine measured steps
          // and enforce the same area and topology limits as seam fitting.
          if ( chosen.restored != details.restored )
          {
            if ( chosen.restored )
              return;
          }
          else if ( score >= best )
          {
            // Two fewer bends on both sides of a seam. A lone extra vertex
            // may simply be the junction needed by an adjoining roof face.
            if ( !projected || vertexCount( zones ) + 4 > vertexCount( selected )
                 || !faithfulPartition( mask, territories, zones ) )
              return;
          }
        }
        selected = std::move( zones );
        selectedHeights = std::move( levels );
        chosen = details;
        // Do not switch back to contact-only ownership for a difference
        // smaller than one sampled cell.
        best = projected ? score - cloud.cellSize * cloud.cellSize : score;
      };
      if ( !territories.isEmpty() )
      {
        consider( territories );
        auto projected = outlines;
        if ( !canceled() && fitSharedOutlines( mask, projected, cloud.cellSize, false, canceled, territories ) )
          consider( std::move( projected ), true );
      }
      if ( !canceled() && fitSharedOutlines( mask, outlines, cloud.cellSize, insetOnly, canceled ) )
        consider( std::move( outlines ) );
      if ( selected.isEmpty() )
        continue;
      outlines = std::move( selected );
      fit.oblique |= chosen.oblique;
      fit.restored |= chosen.restored;
      if ( canceled() )
        return {};
      for ( int i = 0; i < faces.size(); ++i )
      {
        if ( outlines[i].isEmpty() )
          continue;
        auto &region = faces[i].second->region;
        region.height = selectedHeights[i];
        region.wholeSupport = region.entireFootprint || region.geometry.isGeosEqual( footprint );
        region.geometry = outlines[i];
        region.entireFootprint = region.geometry.isGeosEqual( footprint );
        result.append( std::move( region ) );
      }
    }
    return result;
  }

  // A collapsed short edge can hide a step or make a projection fold back.
  // Retry only the drawing stage with a 0.1 mm working mask. A diagonal is
  // replaced only when both original groups support a step and the complete
  // partition still passes the area and topology checks.
  void retrySeamProjection( QVector<RoofRegions::Region> &regions, const QgsGeometry &footprint, const RoofCloud &cloud,
                            const QVector<Surface> &surfaces, QVector<SurfaceGroup> &groups, const std::function<bool()> &canceled )
  {
    constexpr double precision = 1e-4;
    QVector<QgsGeometry> original;
    for ( const auto &region : std::as_const( regions ) )
      original.append( region.geometry );
    if ( regions.size() < 2 || !completePartition( footprint, original ) )
      return;

    auto mask = footprint;
    mask.transformVertices( []( QgsPoint p ) {
      constexpr double scale = 1.0 / precision;
      p.setX( std::round( p.x() * scale ) / scale );
      p.setY( std::round( p.y() * scale ) / scale );
      return p;
    } );
    if ( !mask.isGeosValid() || canceled() )
      return;
    SeamFit retry;
    const auto fitted = fitDrawingRegions( mask, cloud, surfaces, groups, canceled, nullptr, retry );
    if ( !retry.restored || fitted.size() != regions.size() || canceled() )
      return;

    // Return each wall contact to the source ring, including courtyard edges.
    const auto restore = [&]( const QgsPoint &p ) {
      const QgsPointXY xy( p );
      int at, before, after;
      double distance2;
      const auto corner = footprint.closestVertex( xy, at, before, after, distance2 );
      if ( at >= 0 && distance2 <= precision * precision )
        return QgsPoint( corner );
      QgsPointXY projected;
      const double d2 = footprint.closestSegmentWithContext( xy, projected, after, nullptr, 0.0 );
      return d2 >= 0 && d2 <= precision * precision ? QgsPoint( projected ) : p;
    };
    QVector<QgsGeometry> trial;
    for ( int i = 0; i < fitted.size(); ++i )
    {
      if ( fitted[i].height != regions[i].height || canceled() )
        return;
      trial.append( fitted[i].geometry );
      trial.last().transformVertices( restore );
    }
    if ( faithfulPartition( footprint, original, trial ) )
      for ( int i = 0; i < regions.size(); ++i )
        regions[i].geometry = trial[i];
  }
}

bool RoofRegions::partition( const QgsGeometry &footprint, QVector<QgsGeometry> &outlines )
{
  if ( outlines.isEmpty() )
    return true;
  if ( footprint.isEmpty() || !footprint.isGeosValid() )
    return false;

  // Preview and save often receive the same fitted partition. Avoid cutting
  // shared vertices again at the limit of projected-coordinate precision.
  if ( completePartition( footprint, outlines ) )
    return true;

  QgsGeometry remaining = footprint;
  QVector<QgsGeometry> result( outlines.size() );
  for ( int i = 0; i < outlines.size() && !remaining.isEmpty(); ++i )
  {
    const auto &outline = outlines[i];
    if ( outline.isEmpty() || !outline.isGeosValid() )
      return false;
    auto part = remaining.contains( outline ) ? outline : remaining.intersection( outline );
    if ( part.isNull() )
      return false;
    if ( part.type() == Qgis::GeometryType::Unknown )
      part.convertGeometryCollectionToSubclass( Qgis::GeometryType::Polygon );
    if ( part.isEmpty() || part.type() != Qgis::GeometryType::Polygon || part.area() <= 0.0 )
      continue;
    if ( !part.isGeosValid() )
      return false;
    result[i] = part;
    if ( i + 1 < outlines.size() )
    {
      remaining = remaining.difference( part );
      if ( remaining.isNull() || !remaining.isGeosValid() )
        return false;
    }
  }
  // Work on a copy so a failed overlay never leaves a partially clipped selection.
  outlines.swap( result );
  return true;
}

QVector<RoofRegions::Region> RoofRegions::detect( const QgsGeometry &sourceFootprint, const QVector<BuildingRoof::RoofSample> &samples,
                                                 const std::function<bool()> &canceled, Diagnostics *diagnostics )
{
  if ( diagnostics )
  {
    *diagnostics = {};
    diagnostics->croppedPoints = samples.size();
  }
  if ( samples.size() < 7 || sourceFootprint.isEmpty() || sourceFootprint.area() <= 0.0 )
    return {};
  const QgsGeometry footprint = orderedDetectionFootprint( sourceFootprint );
  const RoofCloud cloud = filterFacades( footprint, samples, canceled, diagnostics );
  if ( canceled() || cloud.samples.isEmpty() )
    return {};
  BuildingRoof::RoofSegmentationOptions options;
  options.useRoofHeightBand = false;
  options.allowNegativeElevations = true;
  options.keepAllPlaneComponents = true;
  options.useOrthogonalRoofDistance = true;
  options.minimumInlierCount = 7;
  options.planeResidualThreshold = std::clamp( 0.62 * cloud.cellSize, 0.09, 0.20 );
  auto segmentation = BuildingRoof::segmentRoofCloud( footprint, cloud.samples, options, canceled );
  if ( canceled() )
    return {};
  if ( diagnostics && segmentation.segments.isEmpty() && segmentation.unclassifiedPoints.isEmpty() )
    for ( const auto &sample : cloud.samples )
      segmentation.unclassifiedPoints.append( sample.point );
  recoverRoofPlanePoints( segmentation, cloud, options.planeResidualThreshold, canceled );
  if ( canceled() )
    return {};
  const auto surfaces = roofSurfaces( cloud, footprint, std::move( segmentation ), canceled, diagnostics ? &diagnostics->ransac : nullptr );
  if ( canceled() )
    return {};
  auto groups = groupSurfacePlanes( surfaces, footprint, cloud, canceled, diagnostics );
  if ( canceled() )
    return {};
  SeamFit fit;
  auto regions = fitDrawingRegions( footprint, cloud, surfaces, groups, canceled, diagnostics, fit );
  if ( fit.oblique && !fit.restored && !canceled() )
    retrySeamProjection( regions, footprint, cloud, surfaces, groups, canceled );
  if ( canceled() )
    return {};
  if ( diagnostics )
    for ( const auto &region : std::as_const( regions ) )
      diagnostics->drawingRegions.append( region.geometry );
  return regions;
}
