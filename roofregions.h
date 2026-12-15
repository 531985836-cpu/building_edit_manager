#pragma once

#include "buildingroof.h"

#include <functional>

namespace RoofRegions
{
  struct Region
  {
    QgsGeometry geometry;
    double height = 0.0;
    bool entireFootprint = false;
  };

  struct DiagnosticPoints
  {
    QgsMultiPointXY preview;
    int count = 0;
  };

  struct DiagnosticPlane
  {
    int planeId;
    QgsGeometry outline;
    DiagnosticPoints points;
  };

  struct DiagnosticSegmentation
  {
    QVector<DiagnosticPlane> planes;
    DiagnosticPoints unclassified;
  };

  struct Diagnostics
  {
    int croppedPoints = 0;
    DiagnosticPoints roofPoints;
    DiagnosticPoints steepPoints;
    DiagnosticPoints unreliablePoints;
    DiagnosticSegmentation ransac;
    QVector<QgsGeometry> contourConnections;
    QVector<QgsGeometry> separateConnections;
    QVector<QgsGeometry> unverifiedConnections;
    QVector<QgsGeometry> planeGroups;
    QVector<QgsGeometry> containedGroups;
    QVector<QgsGeometry> drawingRegions;
  };

  // Footprint and sample coordinates use a common local metric CRS.
  QVector<Region> detect( const QgsGeometry &footprint, const QVector<BuildingRoof::RoofSample> &samples,
                          const std::function<bool()> &canceled, Diagnostics *diagnostics = nullptr );
}
