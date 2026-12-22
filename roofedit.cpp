#include "roofedit.h"

#include "buildingeditpreviewbus.h"
#include "roofmodelpipeline.h"
#include "roofaccuracy.h"
#include "roofinteraction.h"
#include "roofregions.h"

#include <qgisinterface.h>
#include <qgs3dmapcanvas.h>
#include <qgs3dmapsettings.h>
#include <qgsapplication.h>
#include <qgscoordinatetransform.h>
#include <qgsexception.h>
#include <qgsfeatureiterator.h>
#include <qgsgeometry.h>
#include <qgslayertree.h>
#include <qgslayertreelayer.h>
#include <qgsmapcanvas.h>
#include <qgsmapmouseevent.h>
#include <qgsmessagebar.h>
#include <qgspointclouddataprovider.h>
#include <qgspointcloudindex.h>
#include <qgspointcloudlayer.h>
#include <qgsproject.h>
#include <qgsrubberband.h>
#include <qgstaskmanager.h>
#include <qgsvectorlayer.h>

#include <QCheckBox>
#include <QComboBox>
#include <QEvent>
#include <QKeySequence>
#include <QMessageBox>
#include <QPushButton>
#include <QSet>
#include <QSignalBlocker>
#include <QTimer>
#include <QWheelEvent>
#include <QKeyEvent>
#include <array>
#include <limits>

namespace
{
  enum class RegionStage { Editing, Pca, Ransac, ContourConnections, PlaneGroups, DrawingRegions };

  struct RoofRegionResult
  {
    QVector<RoofRegions::Region> regions;
    RoofRegions::Diagnostics diagnostics;
    QgsCoordinateReferenceSystem diagnosticCrs;
  };

  class RoofRegionTask : public QgsTask
  {
    public:
      using Completion = std::function<void( QgsTask *, RoofRegionResult &&, const QString & )>;

      RoofRegionTask( QgsGeometry footprint, QgsPointCloudIndex index, QgsCoordinateReferenceSystem buildingCrs,
                      QgsCoordinateReferenceSystem cloudCrs, QgsCoordinateTransformContext context, Completion completion )
        : QgsTask( QObject::tr( "自动识别屋顶绘制区域" ) )
        , mFootprint( std::move( footprint ) )
        , mIndex( std::move( index ) )
        , mBuildingCrs( std::move( buildingCrs ) )
        , mCloudCrs( std::move( cloudCrs ) )
        , mContext( std::move( context ) )
        , mCompletion( std::move( completion ) )
      {}

    protected:
      bool run() override
      {
        try
        {
          return detect();
        }
        catch ( const QgsCsException & )
        {
          mError = QObject::tr( "建筑轮廓与点云之间的坐标转换失败，无法识别屋顶区域。" );
          return false;
        }
      }

      void finished( bool success ) override
      {
        if ( isCanceled() )
          return;
        if ( !success && mError.isEmpty() )
          mError = QObject::tr( "无法完成屋顶区域识别。" );
        mCompletion( this, std::move( mResult ), mError );
      }

    private:
      bool detect()
      {
        const auto canceled = [this] { return isCanceled(); };
        const QgsGeometry sourceFootprint = mFootprint;
        const QgsCoordinateTransform toCloud( mBuildingCrs, mCloudCrs, mContext );
        if ( toCloud.isValid() && mFootprint.transform( toCloud ) != Qgis::GeometryOperationResult::Success )
          return false;
        if ( mFootprint.isEmpty() || !mFootprint.isGeosValid() )
        {
          mError = QObject::tr( "建筑轮廓无效，无法识别屋顶区域。" );
          return false;
        }
        bool complete = false;
        auto samples = RoofModelPipeline::collectFootprintSamples( mFootprint, mIndex, complete, canceled );
        if ( canceled() )
          return false;
        if ( !complete )
        {
          mError = QObject::tr( "未能读取建筑轮廓内的全部点云，重新选择建筑物可重试。" );
          return false;
        }
        setProgress( 45.0 );

        QgsCoordinateReferenceSystem metricCrs = mCloudCrs;
        if ( mCloudCrs.isValid() && mCloudCrs.mapUnits() != Qgis::DistanceUnit::Meters )
        {
          const QgsCoordinateReferenceSystem geographic( QStringLiteral( "EPSG:4326" ) );
          const QgsCoordinateTransform toGeographic( mCloudCrs, geographic, mContext );
          const QgsPointXY center = toGeographic.transform( mFootprint.boundingBox().center() );
          metricCrs = QgsCoordinateReferenceSystem::fromProj(
            QStringLiteral( "+proj=aeqd +lat_0=%1 +lon_0=%2 +datum=WGS84 +units=m +type=crs" )
              .arg( center.y(), 0, 'f', 10 ).arg( center.x(), 0, 'f', 10 ) );
          if ( !metricCrs.isValid() )
            return false;
          const QgsCoordinateTransform toMetric( mCloudCrs, metricCrs, mContext );
          if ( mFootprint.transform( toMetric ) != Qgis::GeometryOperationResult::Success )
            return false;
          for ( int i = 0; i < samples.size(); ++i )
          {
            if ( i % 4096 == 0 && canceled() )
              return false;
            QgsPoint &point = samples[i].point;
            const QgsPointXY xy = toMetric.transform( QgsPointXY( point.x(), point.y() ) );
            point.setX( xy.x() );
            point.setY( xy.y() );
          }
        }

        mResult.regions = RoofRegions::detect( mFootprint, samples, canceled, &mResult.diagnostics );
        mResult.diagnosticCrs = metricCrs.isValid() ? metricCrs : mBuildingCrs;
        const QgsCoordinateTransform toBuilding( metricCrs, mBuildingCrs, mContext );
        for ( RoofRegions::Region &region : mResult.regions )
        {
          if ( canceled() )
            return false;
          if ( region.entireFootprint )
            region.geometry = sourceFootprint;
          else if ( toBuilding.isValid() && region.geometry.transform( toBuilding ) != Qgis::GeometryOperationResult::Success )
            return false;
        }
        return !canceled();
      }

      QgsGeometry mFootprint;
      QgsPointCloudIndex mIndex;
      QgsCoordinateReferenceSystem mBuildingCrs;
      QgsCoordinateReferenceSystem mCloudCrs;
      QgsCoordinateTransformContext mContext;
      Completion mCompletion;
      RoofRegionResult mResult;
      QString mError;
  };
}

RoofEditTool::RoofEditTool( QgsMapCanvas *canvas, QgisInterface *iface )
  : QgsMapTool( canvas )
  , mIface( iface )
  , mCanvas( canvas )
{
  setCursor( Qt::CrossCursor );
  mRoofPreviewTimer = new QTimer( this );
  mRoofPreviewTimer->setSingleShot( true );
  mRoofPreviewTimer->setTimerType( Qt::PreciseTimer );
  mRoofPreviewTimer->setInterval( 180 );
  connect( mRoofPreviewTimer, &QTimer::timeout, this, &RoofEditTool::previewRoofSelection );
  if ( mCanvas )
    connect( mCanvas, &QgsMapCanvas::destinationCrsChanged, this, [this] {
      if ( showingRegionDiagnostics() )
        updateRegionDiagnostics();
    } );
}

RoofEditTool::~RoofEditTool()
{
  cancelAutomaticRegions();
  delete mAccuracy;
  mAccuracy = nullptr;
  mInteraction.reset();
  setTriangleMeshModeEnabled( false );
  clearRoofPreview();
  if ( mWidget )
  {
    mWidget->removeEventFilter( this );
    mWidget->deleteLater();
  }
}

void RoofEditTool::activate()
{
  QgsMapTool::activate();
  if ( mCanvas )
  {
    mCanvas->installEventFilter( this );
    mCanvas->viewport()->installEventFilter( this );
  }
  hideLegacyPointLayers();
  if ( mWidget && mInteraction && mInteraction->hasBuilding() )
  {
    const QString previousCloud = mUI.pointCloudComboBox->currentData().toString();
    refreshPointCloudCombo();
    if ( previousCloud != mUI.pointCloudComboBox->currentData().toString() )
    {
      mRegionDiagnostics.reset();
      mInteraction->setDetectedRegions( {} );
    }
    mWidget->show();
    showBuildingPreview();
    startAutomaticRegions();
    updateRegionDiagnostics();
    syncAccuracyContext();
    scheduleRoofPreview();
  }
}

void RoofEditTool::deactivate()
{
  cancelAutomaticRegions();
  mRegionDiagnosticBands.clear();
  if ( mCanvas )
  {
    mCanvas->removeEventFilter( this );
    mCanvas->viewport()->removeEventFilter( this );
  }
  if ( mAccuracy ) mAccuracy->clear();
  if ( mInteraction )
  {
    mInteraction->cancelDrag();
    mInteraction->setRegionBoundariesVisible( false );
  }
  setTriangleMeshModeEnabled( false );
  clearRoofPreview();
  if ( mWidget )
    mWidget->hide();
  QgsMapTool::deactivate();
}

bool RoofEditTool::eventFilter( QObject *object, QEvent *event )
{
  const bool onCanvas = mCanvas && ( object == mCanvas || object == mCanvas->viewport() );
  if ( mInteraction && event )
  {
    const bool diagnosing = showingRegionDiagnostics();
    if ( event->type() == QEvent::ShortcutOverride || event->type() == QEvent::KeyPress )
    {
      auto *key = static_cast<QKeyEvent *>( event );
      if ( diagnosing && onCanvas && ( key->key() == Qt::Key_Delete || key->key() == Qt::Key_Backspace || key->key() == Qt::Key_Escape ) )
      {
        key->accept();
        if ( event->type() == QEvent::KeyPress && key->key() == Qt::Key_Escape )
          mUI.regionDiagnosticsComboBox->setCurrentIndex( static_cast<int>( RegionStage::Editing ) );
        return true;
      }
      const bool undo = mInteraction->hasBuilding() && key->matches( QKeySequence::Undo );
      const bool deselectRegion = key->key() == Qt::Key_Escape && mInteraction->hasSelectedRegion();
      if ( !diagnosing && event->type() == QEvent::ShortcutOverride && ( undo || deselectRegion ) )
      {
        event->accept();
        return true;
      }
      if ( !diagnosing && event->type() == QEvent::KeyPress && ( onCanvas || undo || deselectRegion ) && mInteraction->keyPress( key ) )
        return true;
    }
    if ( onCanvas && event->type() == QEvent::FocusOut )
      mInteraction->cancelDrag();
    if ( !diagnosing && mCanvas && object == mCanvas->viewport() )
      mInteraction->canvasEvent( event );
    if ( object == mWidget && event->type() == QEvent::Close )
      endBuildingEdit();
  }
  return QgsMapTool::eventFilter( object, event );
}

void RoofEditTool::endBuildingEdit()
{
  cancelAutomaticRegions();
  mRegionDiagnostics.reset();
  mRegionDiagnosticBands.clear();
  if ( mWidget )
  {
    const QSignalBlocker blocker( mUI.regionDiagnosticsComboBox );
    mUI.regionDiagnosticsComboBox->setCurrentIndex( static_cast<int>( RegionStage::Editing ) );
  }
  if ( mAccuracy ) mAccuracy->clear();
  if ( mInteraction ) mInteraction->cancelDrag();
  setTriangleMeshModeEnabled( false );
  clearRoofPreview();
  if ( mInteraction ) mInteraction->reset();
  mCurrentBuilding = QgsFeature();
}

void RoofEditTool::setupUi()
{
  if ( mWidget )
    return;

  mWidget = new QWidget();
  mUI.setupUi( mWidget );
  mWidget->installEventFilter( this );
  for ( QWidget *control : mWidget->findChildren<QWidget *>() )
    control->installEventFilter( this );
  mInteraction = std::make_unique<RoofInteraction>( mCanvas, mIface, mUI, mWidget,
                 [this]() { scheduleRoofPreview(); }, [this]() { scheduleDragPreview(); } );

  mUI.regionDiagnosticsComboBox->addItems( { tr( "绘制区域（编辑）" ), tr( "PCA 去立面" ), tr( "RANSAC 分面" ),
                                             tr( "等高线连通" ), tr( "面片归组" ), tr( "绘制区域结果" ) } );
  mUI.regionDiagnosticsStatus->hide();
  connect( mUI.regionDiagnosticsComboBox, qOverload<int>( &QComboBox::currentIndexChanged ), this, [this] {
    if ( showingRegionDiagnostics() )
      mInteraction->cancelDrag();
    updateRegionDiagnostics();
  } );

  using Type = RoofModelSettings::Type;
  mUI.roofTypeComboBox->addItem( tr( "双坡" ), RoofModelSettings::typeId( Type::Gabled ) );
  mUI.roofTypeComboBox->addItem( tr( "四面" ), RoofModelSettings::typeId( Type::Hipped ) );
  mUI.roofTypeComboBox->addItem( tr( "折线双坡" ), RoofModelSettings::typeId( Type::BrokenGabled ) );
  mUI.roofTypeComboBox->addItem( tr( "圆锥/棱锥" ), RoofModelSettings::typeId( Type::Apex ) );
  mUI.roofTypeComboBox->addItem( tr( "圆柱" ), RoofModelSettings::typeId( Type::Barrel ) );
  mUI.roofTypeComboBox->addItem( tr( "穹顶" ), RoofModelSettings::typeId( Type::Dome ) );
  mUI.roofTypeComboBox->addItem( tr( "棱台" ), RoofModelSettings::typeId( Type::Frustum ) );
  mUI.roofTypeComboBox->addItem( tr( "凹凸" ), RoofModelSettings::typeId( Type::Relief ) );
  mUI.roofTypeComboBox->setCurrentIndex( -1 );

  connect( mUI.roofTypeComboBox, qOverload<int>( &QComboBox::currentIndexChanged ),
           this, [this]( int ) { scheduleRoofPreview(); } );
  connect( mUI.pointCloudComboBox, qOverload<int>( &QComboBox::currentIndexChanged ),
           this, [this]( int ) {
    cancelAutomaticRegions();
    mRegionDiagnostics.reset();
    mInteraction->setDetectedRegions( {} );
    startAutomaticRegions();
    updateRegionDiagnostics();
    scheduleRoofPreview();
  } );
  connect( mUI.deleteRoofButton, &QPushButton::clicked, this, &RoofEditTool::deleteRoofModel );
  connect( mUI.saveRoofButton, &QPushButton::clicked, this, &RoofEditTool::saveRoofModel );
  connect( mUI.triangleMeshCheckBox, &QCheckBox::toggled, this, [this]( bool checked ) {
    if ( checked )
      updateTriangleMeshModeForCurrentBuilding();
    else
      emit BuildingEditPreviewBus::instance()->buildingTriangleMeshModeChanged( mActiveLayer, FID_NULL, false );
    previewRoofSelection();
  } );

  mAccuracy = new RoofAccuracy::Controller( mWidget, mUI, mIface, this );
}

QgsVectorLayer *RoofEditTool::buildingLayerForSearch() const
{
  QgsVectorLayer *nextLayer = qobject_cast<QgsVectorLayer *>( mIface ? mIface->activeLayer() : nullptr );
  if ( isCandidateBuildingLayer( nextLayer ) )
    return nextLayer;
  if ( isCandidateBuildingLayer( mActiveLayer ) )
    return mActiveLayer;

  QgsVectorLayer *fallback = nullptr;
  const auto layers = QgsProject::instance()->layers<QgsVectorLayer *>();
  for ( QgsVectorLayer *layer : layers )
  {
    if ( !isCandidateBuildingLayer( layer ) )
      continue;
    if ( layer->isEditable() )
      return layer;
    if ( !fallback )
      fallback = layer;
  }
  return fallback;
}

bool RoofEditTool::isCandidateBuildingLayer( QgsVectorLayer *layer ) const
{
  if ( !layer || layer->geometryType() != Qgis::GeometryType::Polygon )
    return false;
  const QString name = layer->name();
  if ( RoofModelSettings::isLegacyPointLayer( name )
       || name == QLatin1String( "Roof_Edit_Roof_Preview" ) || name == QLatin1String( "Roof_Edit_Roofs" )
       || name.endsWith( QLatin1String( "_3Dbuilding" ) ) )
    return false;
  return layer->providerType() != QLatin1String( "memory" )
         || layer->fields().indexOf( QStringLiteral( "original_fid" ) ) < 0;
}

void RoofEditTool::refreshPointCloudCombo()
{
  if ( !mWidget )
    return;
  const QString currentId = mUI.pointCloudComboBox->currentData().toString();
  const QSignalBlocker blocker( mUI.pointCloudComboBox );
  mUI.pointCloudComboBox->clear();
  mUI.pointCloudComboBox->addItem( tr( "请选择点云图层..." ), QString() );
  for ( QgsMapLayer *layer : QgsProject::instance()->mapLayers().values() )
  {
    if ( qobject_cast<QgsPointCloudLayer *>( layer ) )
      mUI.pointCloudComboBox->addItem( layer->name(), layer->id() );
  }
  int index = mUI.pointCloudComboBox->findData( currentId );
  if ( index <= 0 && mUI.pointCloudComboBox->count() == 2 )
    index = 1;
  mUI.pointCloudComboBox->setCurrentIndex( index < 0 ? 0 : index );
}

void RoofEditTool::hideLegacyPointLayers()
{
  for ( QgsMapLayer *layer : QgsProject::instance()->mapLayers().values() )
  {
    if ( !RoofModelSettings::isLegacyPointLayer( layer->name() ) )
      continue;
    if ( QgsLayerTreeLayer *node = QgsProject::instance()->layerTreeRoot()->findLayer( layer->id() ) )
      node->setItemVisibilityChecked( false );
    if ( !mIface )
      continue;
    for ( Qgs3DMapCanvas *canvas : mIface->mapCanvases3D() )
    {
      if ( !canvas || !canvas->mapSettings() )
        continue;
      QList<QgsMapLayer *> layers = canvas->mapSettings()->layers();
      if ( layers.removeAll( layer ) )
        canvas->mapSettings()->setLayers( layers );
    }
  }
}

void RoofEditTool::canvasPressEvent( QgsMapMouseEvent *event )
{
  if ( !event )
    return;
  if ( mInteraction && !showingRegionDiagnostics() && mInteraction->press( event ) )
    return;
  if ( event->button() != Qt::LeftButton )
    return;
  const auto hit = selectBuildingAt( event->mapPoint() );
  if ( hit == BuildingHit::Miss )
    return;
  if ( hit == BuildingHit::Current )
  {
    previewRoofSelection();
    return;
  }
  cancelAutomaticRegions();
  mRegionDiagnostics.reset();
  setupUi();
  refreshPointCloudCombo();
  loadRoofSelection();
  mWidget->show();
  showBuildingPreview();
  startAutomaticRegions();
  if ( currentSelection().hasRoof() )
    scheduleRoofPreview();
  updateRegionDiagnostics();
  syncAccuracyContext();
  mWidget->raise();
  mWidget->activateWindow();
}

void RoofEditTool::canvasMoveEvent( QgsMapMouseEvent *event )
{
  if ( mInteraction && !showingRegionDiagnostics() ) mInteraction->move( event );
}

void RoofEditTool::canvasDoubleClickEvent( QgsMapMouseEvent *event )
{
  if ( mInteraction && !showingRegionDiagnostics() && mInteraction->doubleClick( event ) )
    return;
  QgsMapTool::canvasDoubleClickEvent( event );
}

void RoofEditTool::canvasReleaseEvent( QgsMapMouseEvent *event )
{
  if ( mInteraction && !showingRegionDiagnostics() && mInteraction->release( event ) )
    return;
  QgsMapTool::canvasReleaseEvent( event );
}

void RoofEditTool::wheelEvent( QWheelEvent *event )
{
  if ( mInteraction && !showingRegionDiagnostics() && mInteraction->wheel( event ) )
    event->accept();
  else
    QgsMapTool::wheelEvent( event );
}

void RoofEditTool::keyPressEvent( QKeyEvent *event )
{
  if ( mInteraction && !showingRegionDiagnostics() && mInteraction->keyPress( event ) )
    event->ignore(); // QgsMapCanvas treats ignored map-tool keys as consumed.
  else
    QgsMapTool::keyPressEvent( event );
}

RoofEditTool::BuildingHit RoofEditTool::selectBuildingAt( const QgsPointXY &point )
{
  QgsVectorLayer *layer = buildingLayerForSearch();
  if ( !layer )
    return BuildingHit::Miss;
  const double tolerance = mCanvas ? mCanvas->mapUnitsPerPixel() * 8.0 : 1.0;
  const QgsRectangle mapBounds( point.x() - tolerance, point.y() - tolerance, point.x() + tolerance, point.y() + tolerance );
  const QgsRectangle bounds = toLayerCoordinates( layer, mapBounds );
  QgsFeatureIterator it = layer->getFeatures( QgsFeatureRequest( bounds ) );
  QgsFeature feature, bestFeature;
  double bestDistance = std::numeric_limits<double>::max();
  const QgsGeometry clickGeometry = QgsGeometry::fromPointXY( toLayerCoordinates( layer, point ) );
  while ( it.nextFeature( feature ) )
  {
    if ( !feature.hasGeometry() )
      continue;
    const QgsGeometry geometry = feature.geometry();
    if ( geometry.contains( clickGeometry ) )
    {
      bestFeature = feature;
      break;
    }
    const double distance = geometry.distance( clickGeometry );
    if ( distance < bestDistance )
    {
      bestDistance = distance;
      bestFeature = feature;
    }
  }
  if ( !bestFeature.isValid() )
    return BuildingHit::Miss;

  if ( layer == mActiveLayer && mCurrentBuilding.isValid() && mCurrentBuilding.id() == bestFeature.id()
       && mInteraction && mInteraction->hasBuilding() )
    return BuildingHit::Current;

  if ( mAccuracy ) mAccuracy->clear();
  setTriangleMeshModeEnabled( false );
  clearRoofPreview();
  mActiveLayer = layer;
  mCurrentBuilding = bestFeature;
  mActiveLayer->selectByIds( QgsFeatureIds() << bestFeature.id() );
  return BuildingHit::Changed;
}

void RoofEditTool::loadRoofSelection()
{
  const RoofModelSettings::Selection saved = RoofModelSettings::read( mActiveLayer, mCurrentBuilding.id(), false );
  const QSignalBlocker typeBlocker( mUI.roofTypeComboBox );
  const QSignalBlocker cloudBlocker( mUI.pointCloudComboBox );
  const int typeIndex = mUI.roofTypeComboBox->findData( RoofModelSettings::typeId( saved.type ) );
  mUI.roofTypeComboBox->setCurrentIndex( typeIndex );
  if ( !saved.pointCloudLayerId.isEmpty() )
  {
    const int cloudIndex = mUI.pointCloudComboBox->findData( saved.pointCloudLayerId );
    mUI.pointCloudComboBox->setCurrentIndex( cloudIndex < 0 ? 0 : cloudIndex );
  }
  mInteraction->load( mActiveLayer, mCurrentBuilding, saved );
}

void RoofEditTool::cancelAutomaticRegions()
{
  QObject::disconnect( mRegionIndexConnection );
  mRegionIndexConnection = {};
  if ( mRegionTask )
    mRegionTask->cancel();
  mRegionTask.clear();
}

bool RoofEditTool::showingRegionDiagnostics() const
{
  return mWidget && mUI.regionDiagnosticsComboBox->currentIndex() > static_cast<int>( RegionStage::Editing );
}

void RoofEditTool::updateRegionDiagnostics()
{
  mRegionDiagnosticBands.clear();
  if ( !mWidget || !mWidget->isVisible() || !mInteraction )
    return;
  const bool diagnosing = showingRegionDiagnostics();
  mInteraction->setRegionBoundariesVisible( !diagnosing );
  mUI.regionDiagnosticsStatus->setVisible( diagnosing );
  if ( !diagnosing || !mCanvas )
    return;
  if ( !mRegionDiagnostics )
  {
    mUI.regionDiagnosticsStatus->setText( mRegionTask ? tr( "正在计算本栋建筑的分区结果…" )
                                                      : tr( "等待当前建筑和点云的分区结果。" ) );
    return;
  }

  const auto draw = [this]( const QgsGeometry &geometry, const QColor &color ) {
    if ( geometry.isEmpty() )
      return;
    const auto type = geometry.type();
    auto band = std::make_unique<QgsRubberBand>( mCanvas, type );
    band->setStrokeColor( color );
    band->setWidth( type == Qgis::GeometryType::Point ? 1 : 2 );
    if ( type == Qgis::GeometryType::Point )
    {
      band->setFillColor( color );
      band->setIcon( QgsRubberBand::ICON_CIRCLE );
      band->setIconSize( 3.5 );
    }
    else
    {
      QColor fill = color;
      fill.setAlpha( 36 );
      band->setFillColor( fill );
    }
    band->setToGeometry( geometry, mRegionDiagnosticsCrs );
    mRegionDiagnosticBands.push_back( std::move( band ) );
  };
  const auto drawPoints = [&draw]( const QgsMultiPointXY &points, const QColor &color ) {
    if ( !points.isEmpty() )
      draw( QgsGeometry::fromMultiPointXY( points ), color );
  };
  constexpr int paletteSize = 12;
  const auto colorAt = []( int index ) { return QColor::fromHsv( ( 198 + 137 * index ) % 360, 213, 175 ); };
  using OutlineBatches = std::array<QVector<QgsGeometry>, paletteSize>;
  const auto drawOutlines = [&draw, &colorAt]( const OutlineBatches &batches ) {
    for ( int i = 0; i < static_cast<int>( batches.size() ); ++i )
      if ( !batches[i].isEmpty() )
        draw( QgsGeometry::collectGeometry( batches[i] ), colorAt( i ) );
  };
  const auto &diagnostics = *mRegionDiagnostics;
  const auto stage = static_cast<RegionStage>( mUI.regionDiagnosticsComboBox->currentIndex() );
  QString status;
  bool sampled = false;
  if ( stage == RegionStage::Pca )
  {
    drawPoints( diagnostics.roofPoints.preview, QColor( 0, 121, 119 ) );
    drawPoints( diagnostics.unreliablePoints.preview, QColor( 202, 103, 0 ) );
    drawPoints( diagnostics.steepPoints.preview, QColor( 193, 33, 51 ) );
    status = tr( "轮廓内原始点 %1\n体素代表点：青色屋面 %2，红色确认立面 %3，橙色交由 RANSAC 判断 %4。" )
               .arg( diagnostics.croppedPoints ).arg( diagnostics.roofPoints.count ).arg( diagnostics.steepPoints.count )
               .arg( diagnostics.unreliablePoints.count );
    sampled = diagnostics.roofPoints.preview.size() < diagnostics.roofPoints.count
              || diagnostics.steepPoints.preview.size() < diagnostics.steepPoints.count
              || diagnostics.unreliablePoints.preview.size() < diagnostics.unreliablePoints.count;
  }
  else if ( stage == RegionStage::ContourConnections )
  {
    OutlineBatches outlines;
    for ( const auto &plane : diagnostics.ransac.planes )
      if ( plane.outline.type() == Qgis::GeometryType::Polygon )
        outlines[( plane.planeId - 1 ) % paletteSize].append( plane.outline );
    drawOutlines( outlines );
    for ( const auto &line : diagnostics.unverifiedConnections )
      draw( line, QColor( 91, 99, 114 ) );
    for ( const auto &line : diagnostics.contourConnections )
      draw( line, QColor( 222, 77, 20 ) );
    for ( const auto &line : diagnostics.separateConnections )
      draw( line, QColor( 177, 28, 148 ) );
    status = tr( "橙线：同组 %1 处。紫线：分区 %2 处。灰线：待确认 %3 处。" )
             .arg( diagnostics.contourConnections.size() ).arg( diagnostics.separateConnections.size() )
             .arg( diagnostics.unverifiedConnections.size() );
  }
  else if ( stage == RegionStage::PlaneGroups || stage == RegionStage::DrawingRegions )
  {
    const bool grouped = stage == RegionStage::PlaneGroups;
    const auto &areas = grouped ? diagnostics.planeGroups : diagnostics.drawingRegions;
    OutlineBatches outlines;
    int maximumVertices = 0;
    for ( int i = 0; i < areas.size(); ++i )
    {
      QgsGeometry geometry = areas[i];
      if ( geometry.type() == Qgis::GeometryType::Unknown )
        geometry.convertGeometryCollectionToSubclass( Qgis::GeometryType::Polygon );
      if ( geometry.type() == Qgis::GeometryType::Polygon )
      {
        outlines[i % paletteSize].append( geometry );
        if ( stage == RegionStage::DrawingRegions )
        {
          int vertices = 0;
          const auto polygons = geometry.isMultipart() ? geometry.asMultiPolygon() : QgsMultiPolygonXY{ geometry.asPolygon() };
          for ( const auto &polygon : polygons )
            for ( const auto &ring : polygon )
              vertices += std::max( 0, static_cast<int>( ring.size() ) - 1 );
          maximumVertices = std::max( maximumVertices, vertices );
        }
      }
    }
    drawOutlines( outlines );
    status = grouped ? tr( "%1 个面片组，其中 %2 个区域被另一屋面包含。橙色标出被包含区域。" )
                         .arg( areas.size() ).arg( diagnostics.containedGroups.size() )
                       : tr( "提取到 %1 个屋顶绘制区域。返回编辑视图可右键选中。" ).arg( areas.size() );
    if ( stage == RegionStage::DrawingRegions && !areas.isEmpty() )
      status += tr( "\n本次自动识别中，单个区域最多有 %1 个顶点。" ).arg( maximumVertices );
    if ( grouped )
      for ( const auto &area : diagnostics.containedGroups )
        draw( area, QColor( 222, 77, 20 ) );
  }
  else
  {
    const auto &segmentation = diagnostics.ransac;
    OutlineBatches outlines;
    std::array<QgsMultiPointXY, paletteSize> points;
    QSet<int> planeIds;
    int classified = 0;
    sampled = segmentation.unclassified.preview.size() < segmentation.unclassified.count;
    for ( int i = 0; i < segmentation.planes.size(); ++i )
    {
      const auto &plane = segmentation.planes[i];
      const int color = ( plane.planeId - 1 ) % paletteSize;
      if ( plane.outline.type() == Qgis::GeometryType::Polygon )
        outlines[color].append( plane.outline );
      points[color] += plane.points.preview;
      planeIds.insert( plane.planeId );
      classified += plane.points.count;
      sampled = sampled || plane.points.preview.size() < plane.points.count;
    }
    drawOutlines( outlines );
    drawPoints( segmentation.unclassified.preview, QColor( 92, 99, 113 ) );
    for ( int i = 0; i < paletteSize; ++i )
      drawPoints( points[i], colorAt( i ) );
    status = tr( "拟合平面 %1，空间点块 %2，同一拟合平面同色。彩色点 %3，灰色未分类点 %4。" );
    status = status.arg( planeIds.size() ).arg( segmentation.planes.size() ).arg( classified ).arg( segmentation.unclassified.count );
  }
  if ( sampled )
    status += tr( "\n画布抽样显示，数量按全部参与计算的点统计。" );
  mUI.regionDiagnosticsStatus->setText( status );
}

void RoofEditTool::startAutomaticRegions()
{
  if ( mRegionTask || !mWidget || !mWidget->isVisible() || !mActiveLayer || !mCurrentBuilding.isValid()
       || !mInteraction || !mInteraction->hasBuilding() || mRegionDiagnostics || mInteraction->hasDetectedRegions() )
    return;
  const QString layerId = mUI.pointCloudComboBox->currentData().toString();
  auto *cloud = qobject_cast<QgsPointCloudLayer *>( QgsProject::instance()->mapLayer( layerId ) );
  if ( !cloud || !cloud->dataProvider() )
  {
    if ( mIface && mIface->messageBar() )
      mIface->messageBar()->pushMessage( tr( "选择点云图层后将自动识别屋顶绘制区域。" ) );
    return;
  }

  auto *provider = cloud->dataProvider();
  QgsPointCloudIndex index = provider->index();
  if ( !index.isValid() )
  {
    QObject::disconnect( mRegionIndexConnection );
    mRegionIndexConnection = connect( provider, &QgsPointCloudDataProvider::indexGenerationStateChanged, this,
      [this, layerId]( QgsPointCloudDataProvider::PointCloudIndexGenerationState state ) {
        if ( state != QgsPointCloudDataProvider::Indexed || mUI.pointCloudComboBox->currentData().toString() != layerId )
          return;
        QObject::disconnect( mRegionIndexConnection );
        mRegionIndexConnection = {};
        startAutomaticRegions();
      }, Qt::QueuedConnection );
    if ( mIface && mIface->messageBar() )
      mIface->messageBar()->pushMessage( tr( "点云索引就绪后将自动识别屋顶绘制区域。" ) );
    return;
  }

  const QPointer<RoofEditTool> tool( this );
  auto *task = new RoofRegionTask( mCurrentBuilding.geometry(), std::move( index ), mActiveLayer->crs(), cloud->crs(),
                                 QgsProject::instance()->transformContext(),
    [tool]( QgsTask *finished, RoofRegionResult &&result, const QString &error ) {
      if ( !tool || tool->mRegionTask != finished )
        return;
      tool->mRegionTask.clear();
      if ( error.isEmpty() )
      {
        tool->mRegionDiagnostics = std::move( result.diagnostics );
        tool->mRegionDiagnosticsCrs = result.diagnosticCrs;
        tool->mInteraction->setDetectedRegions( result.regions );
        if ( !result.regions.isEmpty() )
          tool->scheduleDragPreview();
      }
      tool->updateRegionDiagnostics();
      if ( tool->mIface && tool->mIface->messageBar() )
      {
        const QString text = !error.isEmpty() ? error : result.regions.isEmpty()
                             ? tool->tr( "未找到有足够点云支撑的屋顶绘制区域。" )
                             : tool->tr( "已识别 %1 个屋顶绘制区域并赋予高程。右键可选区编辑。" ).arg( result.regions.size() );
        tool->mIface->messageBar()->pushMessage( text, error.isEmpty() ? Qgis::MessageLevel::Info : Qgis::MessageLevel::Warning );
      }
    } );
  task->setDependentLayers( { mActiveLayer.data(), cloud } );
  mRegionTask = task;
  QgsApplication::taskManager()->addTask( task );
}

RoofModelSettings::Selection RoofEditTool::currentSelection() const
{
  if ( !mWidget )
    return {};
  RoofModelSettings::Selection selection{ RoofModelSettings::typeFromId( mUI.roofTypeComboBox->currentData().toString() ),
                                          mUI.pointCloudComboBox->currentData().toString() };
  if ( mInteraction ) mInteraction->addToSelection( selection );
  return selection;
}

void RoofEditTool::scheduleRoofPreview()
{
  if ( mInteraction && mInteraction->hasRegions() )
  {
    scheduleDragPreview();
    return;
  }
  if ( mWidget && mWidget->isVisible() && mActiveLayer && mCurrentBuilding.isValid() )
    mRoofPreviewTimer->start( 180 );
}

void RoofEditTool::scheduleDragPreview()
{
  // Render the latest position once per frame, even while input events keep arriving.
  constexpr int frameInterval = 16;
  if ( mWidget && mWidget->isVisible() && mActiveLayer && mCurrentBuilding.isValid()
       && ( !mRoofPreviewTimer->isActive() || mRoofPreviewTimer->remainingTime() > frameInterval ) )
    mRoofPreviewTimer->start( frameInterval );
}

void RoofEditTool::showBuildingPreview()
{
  if ( !mWidget || !mWidget->isVisible() || !mActiveLayer || !mCurrentBuilding.isValid() )
    return;
  const auto preview = RoofInteraction::buildFootprintPreview( mCurrentBuilding.geometry(), currentSelection().regionBaseHeight );
  if ( !preview.success )
    return;
  mLiveRoofPreview = true;
  emit BuildingEditPreviewBus::instance()->roofPreviewChanged( mActiveLayer, mCurrentBuilding.id(), preview.mesh, false );
}

void RoofEditTool::previewRoofSelection()
{
  mRoofPreviewTimer->stop();
  if ( !mWidget || !mWidget->isVisible() || !mActiveLayer || !mCurrentBuilding.isValid() )
    return;
  auto editedSelection = currentSelection();
  editedSelection.preview = true;
  const bool dragging = mInteraction && mInteraction->addDragToSelection( editedSelection );
  auto selection = editedSelection;
  if ( mInteraction )
    mInteraction->addDetectedRegionsToSelection( selection );
  const bool removedRegions = mInteraction && mInteraction->hasRemovedSavedRegions();
  if ( !removedRegions && ( !selection.hasRoof() || ( selection.regions.isEmpty() && selection.pointCloudLayerId.isEmpty() ) ) )
  {
    mRoofPreviewError.clear();
    RoofModelSettings::clearPreview( mActiveLayer, mCurrentBuilding.id() );
    syncAccuracyContext();
    showBuildingPreview();
    return;
  }
  if ( selection.hasRoof() )
  {
    BuildingRoof::MeshResult result;
    if ( RoofInteraction::partitionSelection( mCurrentBuilding.geometry(), selection ) )
      result = RoofModelPipeline::build( mCurrentBuilding.geometry(), selection );
    else
      result.error = tr( "绘制区域边界无效，无法消除重叠。" );
    if ( !result.success && !editedSelection.regions.isEmpty() && selection.regions != editedSelection.regions )
    {
      if ( RoofInteraction::partitionSelection( mCurrentBuilding.geometry(), editedSelection ) )
      {
        result = RoofModelPipeline::build( mCurrentBuilding.geometry(), editedSelection );
        selection = std::move( editedSelection );
      }
    }
    if ( result.success )
    {
      mRoofPreviewError.clear();
      if ( !dragging )
      {
        const auto previous = RoofModelSettings::read( mActiveLayer, mCurrentBuilding.id() );
        if ( !previous.preview || !( previous == selection ) )
          RoofModelSettings::setPreview( mActiveLayer, mCurrentBuilding.id(), selection );
      }
      if ( mAccuracy )
        mAccuracy->setContext( mActiveLayer, mCurrentBuilding.id(), selection, &result.mesh );
      mLiveRoofPreview = true;
      emit BuildingEditPreviewBus::instance()->roofPreviewChanged( mActiveLayer, mCurrentBuilding.id(), result.mesh, dragging );
      return;
    }
    if ( dragging )
      return; // Leave the last valid frame visible while a vertex crosses an invalid position.
    const QString error = result.error.isEmpty() ? tr( "无法生成屋顶网格。" ) : result.error;
    if ( error != mRoofPreviewError && mIface && mIface->messageBar() )
      mIface->messageBar()->pushMessage( tr( "三维预览未更新" ), error, Qgis::MessageLevel::Warning );
    mRoofPreviewError = error;
  }
  syncAccuracyContext();
  if ( !mLiveRoofPreview )
    showBuildingPreview();
}

void RoofEditTool::clearRoofPreview()
{
  mRoofPreviewTimer->stop();
  mRoofPreviewError.clear();
  if ( RoofModelSettings::clearPreview( mActiveLayer, mCurrentBuilding.id() ) || mLiveRoofPreview )
    notifyRoofModelChanged();
}

void RoofEditTool::notifyRoofModelChanged()
{
  mLiveRoofPreview = false;
  if ( mActiveLayer && mCurrentBuilding.isValid() )
    emit BuildingEditPreviewBus::instance()->roofModelChanged( mActiveLayer, mCurrentBuilding.id() );
}

void RoofEditTool::setTriangleMeshModeEnabled( bool enabled )
{
  if ( mWidget )
  {
    const QSignalBlocker blocker( mUI.triangleMeshCheckBox );
    mUI.triangleMeshCheckBox->setChecked( enabled );
  }
  emit BuildingEditPreviewBus::instance()->buildingTriangleMeshModeChanged(
    mActiveLayer, enabled && mCurrentBuilding.isValid() ? mCurrentBuilding.id() : FID_NULL,
    enabled && mCurrentBuilding.isValid() );
}

void RoofEditTool::updateTriangleMeshModeForCurrentBuilding()
{
  if ( mWidget && mUI.triangleMeshCheckBox->isChecked() )
    setTriangleMeshModeEnabled( true );
}

void RoofEditTool::deleteRoofModel()
{
  mRoofPreviewTimer->stop();
  if ( !mActiveLayer || !mCurrentBuilding.isValid() )
  {
    QMessageBox::warning( mWidget, tr( "提示" ), tr( "请先选择建筑物。" ) );
    return;
  }
  cancelAutomaticRegions();
  setTriangleMeshModeEnabled( false );
  if ( mInteraction ) mInteraction->clearRegions();
  mRoofPreviewTimer->stop();
  RoofModelSettings::save( mActiveLayer, mCurrentBuilding.id(), {} );
  RoofModelSettings::clearPreview( mActiveLayer, mCurrentBuilding.id() );
  {
    const QSignalBlocker blocker( mUI.roofTypeComboBox );
    mUI.roofTypeComboBox->setCurrentIndex( -1 );
  }
  syncAccuracyContext();
  notifyRoofModelChanged();
  QMessageBox::information( mWidget, tr( "提示" ), tr( "已删除当前建筑物的屋顶模型。" ) );
}

void RoofEditTool::saveRoofModel()
{
  mRoofPreviewTimer->stop();
  if ( !mActiveLayer || !mCurrentBuilding.isValid() )
  {
    QMessageBox::warning( mWidget, tr( "提示" ), tr( "请先选择建筑物。" ) );
    return;
  }
  if ( mInteraction && mInteraction->hasUnfinishedEdit() )
  {
    QMessageBox::warning( mWidget, tr( "提示" ), tr( "草图可按 Enter 完成，屋脊也可用鼠标右键确认。拖动时请先松开鼠标，或按 Esc 取消。" ) );
    return;
  }
  auto selection = currentSelection();
  if ( mInteraction )
    mInteraction->addDetectedRegionsToSelection( selection );
  const bool removedRoof = !selection.hasRoof() && mInteraction && mInteraction->hasRemovedSavedRegions();
  if ( !selection.hasRoof() && !removedRoof )
  {
    QMessageBox::warning( mWidget, tr( "提示" ), tr( "请先绘制区域，或选择自动建模的屋顶类型。" ) );
    return;
  }
  QgsPointCloudLayer *cloud = qobject_cast<QgsPointCloudLayer *>(
    QgsProject::instance()->mapLayer( selection.pointCloudLayerId ) );
  if ( !removedRoof && selection.regions.isEmpty() && ( !cloud || !cloud->dataProvider() ) )
  {
    QMessageBox::warning( mWidget, tr( "提示" ), tr( "请先选择点云图层。" ) );
    return;
  }

  mCurrentBuilding = mActiveLayer->getFeature( mCurrentBuilding.id() );
  if ( !mCurrentBuilding.isValid() )
    return;
  if ( !removedRoof )
  {
    if ( !RoofInteraction::partitionSelection( mCurrentBuilding.geometry(), selection ) )
    {
      QMessageBox::warning( mWidget, tr( "错误" ), tr( "无法得到无重叠的绘制区域，请检查区域边界。此次未保存。" ) );
      return;
    }
    const BuildingRoof::MeshResult result = RoofModelPipeline::build( mCurrentBuilding.geometry(), selection );
    if ( !result.success )
    {
      clearRoofPreview();
      QMessageBox::warning( mWidget, tr( "错误" ), result.error );
      return;
    }
  }

  RoofModelSettings::save( mActiveLayer, mCurrentBuilding.id(), selection );
  RoofModelSettings::clearPreview( mActiveLayer, mCurrentBuilding.id() );
  setTriangleMeshModeEnabled( false );
  notifyRoofModelChanged();
  QMessageBox::information( mWidget, tr( "提示" ), removedRoof ? tr( "已保存区域删除。" ) : tr( "屋顶模型已保存。" ) );
  mActiveLayer->removeSelection();
  mWidget->hide();
  endBuildingEdit();
}

void RoofEditTool::syncAccuracyContext()
{
  if ( mAccuracy )
    mAccuracy->setContext( mActiveLayer, mCurrentBuilding.isValid() ? mCurrentBuilding.id() : FID_NULL, currentSelection() );
}

