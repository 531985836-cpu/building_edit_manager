#pragma once

#include "roofmodelsettings.h"
#include "roofregions.h"

#include <QPointer>
#include <QPoint>
#include <QSet>
#include <functional>
#include <memory>
#include <optional>

class QKeyEvent;
class QEvent;
class QWheelEvent;
class QgisInterface;
class QgsMapCanvas;
class QgsMapMouseEvent;
class QgsRubberBand;
namespace Ui { class roofedit; }

class RoofInteraction
{
  public:
    RoofInteraction( QgsMapCanvas *canvas, QgisInterface *iface, Ui::roofedit &ui,
                     QObject *context, std::function<void()> changed, std::function<void()> previewChanged = {} );
    ~RoofInteraction();

    void load( QgsVectorLayer *layer, const QgsFeature &building, const RoofModelSettings::Selection &saved );
    void setDetectedRegions( const QVector<RoofRegions::Region> &regions );
    void setRegionBoundariesVisible( bool visible );
    void reset();
    void clearRegions();
    void addToSelection( RoofModelSettings::Selection &selection ) const;
    void addDetectedRegionsToSelection( RoofModelSettings::Selection &selection ) const;
    static bool partitionSelection( const QgsGeometry &footprint, RoofModelSettings::Selection &selection );
    bool addDragToSelection( RoofModelSettings::Selection &selection );
    bool hasRegions() const { return !mRegions.isEmpty(); }
    bool hasDetectedRegions() const { return !mDetectedRegions.isEmpty(); }
    bool hasSelectedRegion() const { return mAdjustingRegionIndex >= 0; }
    bool hasBuilding() const;
    bool hasUnfinishedEdit() const;
    bool hasRemovedSavedRegions() const;
    bool press( QgsMapMouseEvent *event );
    bool release( QgsMapMouseEvent *event );
    bool doubleClick( QgsMapMouseEvent *event );
    void canvasEvent( QEvent *event );
    void move( QgsMapMouseEvent *event );
    bool wheel( QWheelEvent *event );
    bool keyPress( QKeyEvent *event );
    void undo();
    bool cancelDrag();

    static BuildingRoof::MeshResult buildFootprintPreview( const QgsGeometry &geometry, double height );
    static BuildingRoof::MeshResult build( const QgsGeometry &geometry,
                                           const RoofModelSettings::Selection &selection );

  private:
    struct RegionPoint
    {
      QgsPointXY point;
      int boundaryVertex = -1;
      bool intermediate = false;
    };

    struct UndoState
    {
      QVariantList regions;
      QSet<QString> dismissedDetectedRegions;
      int selectedRegion = -1;
      bool ridgeSelected = false;
    };

    bool setRegions( QVariantList regions );
    bool setRegion( int index, QVariantMap region );
    void removeLastSketchPoint();
    int selectedRegion() const;
    void updateDeleteRidgeButton();
    void deleteSelectedRoofShape();

    void setDrawing( bool enabled );
    void cancelDraft();
    bool switchRegion( const QgsPointXY &mapPoint );
    int regionAt( const QgsPointXY &mapPoint, int after = -1, bool includeWhole = true, bool includeOpenings = true, bool includeRemainder = true ) const;
    enum class DetectedRegionHit { Surface, LocalSurface, WholeFootprint };
    int adoptDetectedRegion( const QgsGeometry &point, DetectedRegionHit hit = DetectedRegionHit::Surface, double snapPixels = 0.0 );
    bool isDismissedDetectedRegion( const QVariantMap &region ) const;
    void selectRegion( int index );
    void selectWholeFootprint();
    void deselectRegion();
    enum class RegionKind { Drawn, Whole };
    void addRegion( const QgsGeometry &region, RegionKind kind = RegionKind::Drawn );
    void finishRegionSketch( bool allowSplit );
    bool frustumMode() const;
    int slopeConnectionUpper( int activeUpper, int activeLower ) const;
    void setSlopeConnection( bool slope );
    void setRoofOpening( bool opening );
    bool initializeFrustum( QVariantList &regions, int index );
    bool editRegionVertex( QgsMapMouseEvent *event );
    bool canMoveRegionVertices() const;
    QgsGeometry activeRegionShape() const;
    std::optional<QgsPointXY> regionVertexAt( const QgsGeometry &shape, const QgsPointXY &mapPoint ) const;
    std::optional<QgsPointXY> regionEdgeAt( const QgsGeometry &shape, const QgsPointXY &mapPoint ) const;
    enum class VertexEdit { Move, Insert, Remove };
    bool modifyRegionVertex( VertexEdit operation, const QgsPointXY &from, QgsPointXY to = {},
                             QVariantList *preview = nullptr, QString *failure = nullptr );
    QgsPointXY regionDragTarget( QgsMapMouseEvent *event, const QgsPointXY &from ) const;
    RegionPoint regionPoint( QgsMapMouseEvent *event ) const;
    QVector<RegionPoint> traceSelectedSegment( const RegionPoint &cursor ) const;
    QVector<RegionPoint> traceBoundary( const RegionPoint &from, const RegionPoint &to ) const;
    bool splitRegions( const QgsPolylineXY &vertices );
    void updateInteriorRegions();
    void updateRegionBoundaries();
    void highlightBoundary( int vertex );
    void updateOutline( const QgsPointXY *cursor = nullptr, const QVector<RegionPoint> &trace = {} );
    void setRidgeDrawing( bool enabled );
    void cancelRidge();
    bool pressRidge( QgsMapMouseEvent *event );
    void pickRidge( int index, QgsMapMouseEvent *event );
    bool selectRidgeRegion( int index );
    int ridgeAt( const QgsPointXY &mapPoint ) const;
    QgsGeometry visibleRidge( int index ) const;
    void updateStoredRidges();
    bool startRidgeAdjustment();
    QVector<BuildingRoof::RoofSample> collectRidgeSamples( const QgsGeometry &component ) const;
    bool fitDrawnRidge( const QgsGeometry &component, RoofModelSettings::Type type, QgsPolylineXY &ridge,
                       double &eave, double &lift, QVector<BuildingRoof::RoofSample> &samples,
                       BuildingRoof::GableSideWidths &widths ) const;
    bool restoreRidge();
    void setRidgeHeights( double eave, double lift );
    void previewRidge( QgsPolylineXY ridge, const QgsGeometry &component, RoofModelSettings::Type type,
                       double eave, double lift, QVector<BuildingRoof::RoofSample> samples,
                       BuildingRoof::GableSideWidths widths );
    void applyRidge();
    QVariantMap ridgeRegionValue( const QgsPolylineXY &ridge, const BuildingRoof::GableSideWidths &widths ) const;
    void notifyPreviewChanged();
    void startRidgeDrag( QgsMapMouseEvent *event );
    QgsPolylineXY draggedRidge( QgsMapMouseEvent *event ) const;
    QgsPointXY ridgePoint( QgsMapMouseEvent *event ) const;
    void updateRidgeOutline( const QgsPointXY *cursor = nullptr, const QgsPolylineXY &preview = {} );
    void message( const QString &text, Qgis::MessageLevel level = Qgis::MessageLevel::Info ) const;

    QPointer<QgsMapCanvas> mCanvas;
    QPointer<QgisInterface> mIface;
    QPointer<QgsVectorLayer> mLayer;
    Ui::roofedit &mUi;
    std::function<void()> mChanged;
    std::function<void()> mPreviewChanged;
    std::unique_ptr<QgsRubberBand> mOutline;
    std::unique_ptr<QgsRubberBand> mBoundaryOutline;
    std::unique_ptr<QgsRubberBand> mBoundaryHighlight;
    std::unique_ptr<QgsRubberBand> mVertexHandles;
    std::unique_ptr<QgsRubberBand> mRidgeOutline;
    std::unique_ptr<QgsRubberBand> mStoredRidgeOutline;
    QgsGeometry mFootprint;
    QgsGeometry mRegionBoundary;
    QgsGeometry mMapRegionBoundary;
    QgsMultiPolylineXY mBoundaryPaths;
    QVariantList mRegions;
    QVariantList mDetectedRegions;
    QVariantList mInteriorRegions;
    QSet<QString> mDismissedDetectedRegions;
    bool mRegionBoundariesVisible = true;
    QVector<UndoState> mUndoHistory;
    bool mHadSavedRegions = false;
    QVector<RegionPoint> mVertices;
    QgsGeometry mAdjustingRegion;
    int mAdjustingRegionIndex = -1;
    std::optional<QgsPointXY> mMovingVertex;
    std::optional<QgsPointXY> mVertexPreview;
    std::optional<QPoint> mVertexPress;
    std::optional<QPoint> mMiddlePress;
    QgsPolylineXY mRidgeVertices;
    QgsGeometry mRidgeBoundary;
    QgsGeometry mMapRidgeBoundary;
    int mRidgeRegion = -1;
    bool mAdjustingRidge = false;
    RoofModelSettings::Type mRidgeType = RoofModelSettings::Type::None;
    QVector<BuildingRoof::RoofSample> mRidgeSamples;
    BuildingRoof::GableSideWidths mGableWidths{};
    QgsGeometry mRidgeComponent;
    std::optional<QgsPointXY> mRidgeDragStart;
    QgsPolylineXY mRidgeDragPreview;
    int mDraggedRidgeVertex = -1;
    double mBaseHeight = 3.0;
};
