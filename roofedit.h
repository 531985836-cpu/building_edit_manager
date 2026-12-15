#pragma once

#include <qgsfeature.h>
#include <qgsmaptool.h>
#include <QPointer>
#include <QWidget>
#include <memory>
#include <optional>
#include <vector>

#include "roofmodelsettings.h"
#include "roofregions.h"
#include "ui_roofedit.h"

class QgisInterface;
class QgsMapCanvas;
class QgsPointCloudLayer;
class QgsRubberBand;
class QgsTask;
class QgsVectorLayer;
class QTimer;
class RoofInteraction;
namespace RoofAccuracy { class Controller; }

class RoofEditTool : public QgsMapTool
{
    Q_OBJECT

  public:
    explicit RoofEditTool( QgsMapCanvas *canvas, QgisInterface *iface );
    ~RoofEditTool() override;
    void activate() override;
    void deactivate() override;
    void canvasPressEvent( QgsMapMouseEvent *event ) override;
    void canvasDoubleClickEvent( QgsMapMouseEvent *event ) override;
    void canvasMoveEvent( QgsMapMouseEvent *event ) override;
    void canvasReleaseEvent( QgsMapMouseEvent *event ) override;
    void wheelEvent( QWheelEvent *event ) override;
    void keyPressEvent( QKeyEvent *event ) override;

  protected:
    bool eventFilter( QObject *object, QEvent *event ) override;

  private:
    void setupUi();
    QgsVectorLayer *buildingLayerForSearch() const;
    void endBuildingEdit();
    bool isCandidateBuildingLayer( QgsVectorLayer *layer ) const;
    void refreshPointCloudCombo();
    void hideLegacyPointLayers();
    enum class BuildingHit { Miss, Current, Changed };
    BuildingHit selectBuildingAt( const QgsPointXY &point );
    void loadRoofSelection();
    void startAutomaticRegions();
    void cancelAutomaticRegions();
    bool showingRegionDiagnostics() const;
    void updateRegionDiagnostics();
    RoofModelSettings::Selection currentSelection() const;
    void scheduleRoofPreview();
    void scheduleDragPreview();
    void showBuildingPreview();
    void previewRoofSelection();
    void clearRoofPreview();
    void deleteRoofModel();
    void saveRoofModel();
    void notifyRoofModelChanged();
    void setTriangleMeshModeEnabled( bool enabled );
    void updateTriangleMeshModeForCurrentBuilding();
    void syncAccuracyContext();

    QPointer<QgisInterface> mIface;
    QPointer<QgsMapCanvas> mCanvas;
    QPointer<QWidget> mWidget;
    Ui::roofedit mUI;
    std::unique_ptr<RoofInteraction> mInteraction;
    QPointer<QgsVectorLayer> mActiveLayer;
    QgsFeature mCurrentBuilding;
    QTimer *mRoofPreviewTimer = nullptr;
    QPointer<QgsTask> mRegionTask;
    QMetaObject::Connection mRegionIndexConnection;
    std::optional<RoofRegions::Diagnostics> mRegionDiagnostics;
    QgsCoordinateReferenceSystem mRegionDiagnosticsCrs;
    std::vector<std::unique_ptr<QgsRubberBand>> mRegionDiagnosticBands;
    bool mLiveRoofPreview = false;
    QString mRoofPreviewError;
    RoofAccuracy::Controller *mAccuracy = nullptr;
};
