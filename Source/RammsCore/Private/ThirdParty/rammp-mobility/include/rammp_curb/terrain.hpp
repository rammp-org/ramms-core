#pragma once

#include "rammp_terrain/terrain.hpp"

/** The ground a crossing goes over is rammp_terrain's; fit_terrain (terrain_fit.hpp) finds it. */
namespace rammp::curb {
using terrain::Plane;
using terrain::Terrain;
} // namespace rammp::curb
