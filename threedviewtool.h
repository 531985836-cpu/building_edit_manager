#pragma once

#include <qgsmaptool.h>
#include <qgsrubberband.h>
#include <qgsfeature.h>
#include <QWidget>
#include <QPoint>
#include <QMatrix4x4>
#include <QPair>
#include <QPointer>
#include <QTimer>

#include "buildingroof.h"
#include "ui_threedview.h"

class QgsVectorLayer;
class QgsMapLayer;
class QgsMapCanvas;
class QgsPointCloudLayer;
class QgsRasterLayer;
class Qgs3DMapScene;
class Qgs3DMapSettings;
class QgsMaterial;
class QgisInterface;
namespace Qt3DCore
{
  class QEntity;
}
namespace Qt3DRender
{
  class QAttribute;
  class QBuffer;
  class QGeometry;
  class QGeometryRenderer;
}
namespace Qt3DExtras
{
  class QPhongMaterial;
}

struct MeshData
{
    QVector<QgsPoint> vertices;
    QVector<int> indices;
    bool smoothRoof = false;
    bool isEmpty() const { return vertices.isEmpty(); }
};

class BuildMesh
{
  public:
    static MeshData build( const QgsGeometry &geom, double height );
};

class ThreeDViewTool : public QgsMapTool
{
    Q_OBJECT

  public:
    explicit ThreeDViewTool( QgsMapCanvas *canvas, QgisInterface *iface );
    ~ThreeDViewTool() override;

    void deactivate() override;
    void activate() override;

  protected:
    bool eventFilter( QObject *obj, QEvent *event ) override;
    bool mDebugShowTempLayer = false;

  private:
    // UI 交互
    void showFieldSelectUI();
    void setupUI();
    void refreshLayerList();
    void updateFieldsCombo();
    void confirmSelection();
    void cancelSelection();

    // 3D 构建与同步
    void updateFeature3D( const QgsFeature &originFeat );
    void clearDisplayedMeshCache();
    void refreshMemoryData();
    QgsFeatureList buildBuildingFromMesh( const MeshData &mesh, const QMatrix4x4 &mat );
    void ensureLayerIn3DView( QgsMapLayer *layer );
    void addLoadedPointCloudLayersTo3DView();
    void configurePointCloudRenderers( QgsPointCloudLayer *layer );
    void applyBuildingTriangleMeshMode();
    void hideActiveLayerForTriangleMesh();
    void restoreLayerVisibilityAfterTriangleMesh();
    void ensureWireframeLayer();
    void clearWireframeLayer();
    void updateWireframeLayer( QgsVectorLayer *layer, QgsFeatureId fid );
    void updateWireframeLayerFromMesh( const MeshData &mesh, QgsFeatureId fid );
    void ensureRoofSegmentationLayer();
    void clearRoofSegmentationLayer();
    void updateRoofSegmentationLayer( QgsVectorLayer *layer, QgsFeatureId fid );
    QgsFeatureList buildStructuralWireframe( const MeshData &mesh, QgsFeatureId fid ) const;
    void cleanup3DState();
    void refresh3DCanvases();
    void applyFeature3DUpdate( QgsFeatureId fid );
    void flushPendingFeatureUpdates();
    void removeTempFeatures( const QgsFeatureIds &fids );
    MeshData buildMeshForFeature( const QgsFeature &feature, double height );
    void ensurePreviewEntity( Qgs3DMapScene *scene );
    bool renderPreview( QgsVectorLayer *layer, const QgsFeatureIds &fids, const QVector<MeshData> &meshes, QgsFeatureId roofFid = FID_NULL );
    QVector<float> previewVertexData( QgsVectorLayer *layer, const Qgs3DMapSettings &settings,
                                      const QVector<MeshData> &meshes, bool wireframe ) const;
    void clearPreviewEntity();

  private slots:
    void addVectorData();
    void addPointCloudData();
    void addRasterData();
    void onFeatureUpdated( QgsFeatureId fid );
    void onFeaturesDeleted( const QgsFeatureIds &fids );
    void onLayerChanged( int index );
    void onFeatureAdded( QgsFeatureId fid );
    void onHeightPreviewChanged( QgsVectorLayer *layer, const QgsFeatureIds &fids, const QString &heightFieldName, double height );
    void onHeightPreviewFinished( QgsVectorLayer *layer, const QgsFeatureIds &fids, const QString &heightFieldName, double height );
    void onRoofPreviewChanged( QgsVectorLayer *layer, QgsFeatureId fid, const BuildingRoof::Mesh &mesh, bool dragging );
    void onRoofModelChanged( QgsVectorLayer *layer, QgsFeatureId fid );
    void onBuildingTriangleMeshModeChanged( QgsVectorLayer *layer, QgsFeatureId fid, bool enabled );

  private:
    // UI 成员
    QPointer<QWidget> mWidget = nullptr;
    Ui::threedview mUI;

    // 核心数据
    QPointer<QgsMapCanvas> mCanvas = nullptr;
    QPointer<QgisInterface> mIface = nullptr;

    QPointer<QgsVectorLayer> mActiveLayer = nullptr;
    QPointer<QgsVectorLayer> mTempLayer = nullptr;
    QPointer<QgsVectorLayer> mWireframeLayer = nullptr;
    QPointer<QgsVectorLayer> mRoofSegmentationLayer = nullptr;
    QPointer<QgsVectorLayer> mDisplayedMeshLayer = nullptr;
    QgsFeatureId mDisplayedMeshFid = FID_NULL;
    MeshData mDisplayedMesh;
    QList<QMetaObject::Connection> mDisplayedMeshConnections;

    bool mShowRoofSegmentationDebug = false;
    QString mSelectedHeightField;
    bool mBuildingTriangleMeshMode = false;
    bool mTriangleMeshHiddenLayerWasVisible = false;
    bool mTriangleMeshHasHiddenLayerState = false;
    QString mTriangleMeshHiddenLayerId;
    QgsFeatureId mWireframeFid = FID_NULL;

    // 鼠标交互状态
    QgsRubberBand *mRubberBand = nullptr;
    bool mDragging = false;
    bool mIsBoxSelecting = false;
    QgsPointXY mStartPoint;
    QPoint mStartScreenPoint;

    // 存储映射
    QMap<QString, QgsVectorLayer *> mTempLayersMap;
    QgsFeatureIds mPendingFeatureUpdates;
    QTimer *mFeatureUpdateTimer = nullptr;
    QPointer<QgsVectorLayer> mPreviewLayer;
    QgsFeatureIds mPreviewFids;
    QgsFeatureId mRoofPreviewFid = FID_NULL;
    QPointer<Qt3DCore::QEntity> mPreviewEntity = nullptr;
    QPointer<Qt3DRender::QGeometryRenderer> mPreviewRenderer = nullptr;
    QPointer<Qt3DRender::QGeometry> mPreviewGeometry = nullptr;
    QPointer<Qt3DRender::QBuffer> mPreviewVertexBuffer = nullptr;
    QPointer<Qt3DRender::QAttribute> mPreviewPositionAttribute = nullptr;
    QPointer<Qt3DRender::QAttribute> mPreviewNormalAttribute = nullptr;
    QPointer<Qt3DExtras::QPhongMaterial> mPreviewMaterial = nullptr;
    QPointer<QgsMaterial> mPreviewLineMaterial = nullptr;
};
