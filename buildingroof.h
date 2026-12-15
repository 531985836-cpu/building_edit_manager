#pragma once

#include <qgsgeometry.h>
#include <qgspoint.h>

#include <QList>
#include <QPair>
#include <QString>
#include <QVector>
#include <array>
#include <functional>

class BuildingRoof
{
  public:
    static constexpr double RIDGE_HEIGHT_AVERAGE_THRESHOLD = 5.0;

    struct RoofPoint
    {
      QgsPoint point;
      QString type;
    };

    struct RoofSample
    {
      QgsPoint point;
    };

    struct SpatialRoofPlane
    {
      bool success = false;
      QgsPoint origin;
      double normal[3] = { 0.0, 0.0, 1.0 };
      double rmse = 0.0;
      double majorSpread = 0.0;
      double minorSpread = 0.0;
    };

    static SpatialRoofPlane fitLocalRoofPlane( const QVector<QgsPoint> &points );

    struct Mesh
    {
      QVector<QgsPoint> vertices;
      QVector<int> indices;
      QVector<QPair<QgsPoint, QgsPoint>> structureLines;
      bool isEmpty() const { return vertices.isEmpty() || indices.isEmpty(); }
    };

    struct MeshResult
    {
      bool success = false;
      QString error;
      Mesh mesh;
    };

    using GableSideWidths = std::array<double, 2>;

    struct RidgePrediction
    {
      QgsPolylineXY ridge;
      double eaveHeight = 0.0;
      double ridgeHeight = 0.0;
      QVector<RoofSample> samples;
      GableSideWidths gableWidths{}; // Run to the common eave datum, in negative/positive ridge-side order.
    };

    struct RoofPlanePatch
    {
      QgsGeometry geometry;
      double gradientX = 0.0;
      double gradientY = 0.0;
      double fractionAtBend = 1.0;
    };

    struct RoofPlaneSegment
    {
      int id = 0;
      bool meetsAreaReference = false;
      double projectedAreaRatio = 0.0;
      double normalX = 0.0;
      double normalY = 0.0;
      double normalZ = 1.0;
      QgsPoint planeOrigin;
      QVector<QgsPoint> points;
    };

    struct RoofPlaneSegmentation
    {
      QVector<RoofPlaneSegment> segments;
      QVector<QgsPoint> unclassifiedPoints;
    };

    struct RoofSegmentationOptions
    {
      bool horizontalOnly = false;
      bool useRoofHeightBand = true;
      bool splitConnectedComponents = true;
      bool allowVerticalPlanes = false; // Use orthogonal 3D plane fitting, including facades.
      double areaReferenceRatio = 0.06;
      int minimumInlierCount = 24;
      double minimumInlierFraction = 0.0;
      double planeResidualThreshold = 0.0;
      int maximumPlanes = 0; // Zero means no plane-count limit.
      bool keepAllPlaneComponents = false; // Use fit support only and return each connected component separately.
      bool allowNegativeElevations = false;
      bool useHeightAwareDbscan = false;
      bool useOrthogonalRoofDistance = false; // Use perpendicular residuals while limiting the fit to roof slopes.
    };

    // Automatic roof builders use only marker types/counts; input marker coordinates are ignored.
    static MeshResult buildFlatReliefPrismMesh( const QgsGeometry &buildingGeometry, double buildingHeight, const QList<RoofPoint> &roofPoints, const QVector<RoofSample> &pointCloudSamples = QVector<RoofSample>() );
    static MeshResult buildClusteredFlatTopHippedRoofPrismMesh( const QgsGeometry &buildingGeometry, double buildingHeight, const QList<RoofPoint> &roofPoints, const QVector<RoofSample> &pointCloudSamples = QVector<RoofSample>() );
    static MeshResult buildCurvedRoofPrismMesh( const QgsGeometry &buildingGeometry, double buildingHeight, const QList<RoofPoint> &roofPoints, const QVector<RoofSample> &pointCloudSamples = QVector<RoofSample>() );
    static MeshResult buildApexRoofPrismMesh( const QgsGeometry &buildingGeometry, double buildingHeight, const QList<RoofPoint> &roofPoints, const QVector<RoofSample> &pointCloudSamples = QVector<RoofSample>() );
    static MeshResult buildGabledRoofPrismMesh( const QgsGeometry &buildingGeometry, double buildingHeight, const QList<RoofPoint> &roofPoints, const QVector<RoofSample> &pointCloudSamples = QVector<RoofSample>(), RidgePrediction *prediction = nullptr );
    static MeshResult buildHippedRoofPrismMesh( const QgsGeometry &buildingGeometry, double buildingHeight, const QList<RoofPoint> &roofPoints, const QVector<RoofSample> &pointCloudSamples = QVector<RoofSample>(), RidgePrediction *prediction = nullptr );
    static MeshResult buildRoofPrismMesh( const QgsGeometry &buildingGeometry, double buildingHeight, const QList<RoofPoint> &roofPoints, const QVector<RoofSample> &pointCloudSamples );
    static QVector<RoofPlanePatch> bentGabledSurface( const QgsGeometry &footprint, const QgsPolylineXY &ridge );
    static RoofPlaneSegmentation segmentRoofCloud( const QgsGeometry &buildingGeometry, const QVector<RoofSample> &pointCloudSamples,
                                                   const RoofSegmentationOptions &options = RoofSegmentationOptions(),
                                                   const std::function<bool()> &canceled = {} );
    static RoofPlaneSegmentation segmentFlatTopRoofCloud( const QgsGeometry &buildingGeometry, const QVector<RoofSample> &pointCloudSamples,
                                                          QVector<RoofSample> *roofSamples = nullptr );
    static QVector<RoofSample> upperRoofObservations( const QgsGeometry &geometry, const QVector<RoofSample> &samples );
    static RoofPlaneSegmentation segmentRoofPlanesForDebug( const QgsGeometry &buildingGeometry, const QVector<RoofSample> &pointCloudSamples, bool preserveSmallEndPlanes = false );
};
