#pragma once

#include "roofmodelsettings.h"

#include <functional>

class QgsPointCloudIndex;

namespace RoofModelPipeline
{
  QVector<BuildingRoof::RoofSample> collectSamples( const QgsGeometry &geometry, const QString &pointCloudLayerId, bool *complete = nullptr );
  QVector<BuildingRoof::RoofSample> collectFootprintSamples( const QgsGeometry &geometry, QgsPointCloudIndex index,
                                                            bool &complete, const std::function<bool()> &canceled );
  BuildingRoof::MeshResult build( const QgsGeometry &geometry, const RoofModelSettings::Selection &selection );
}
