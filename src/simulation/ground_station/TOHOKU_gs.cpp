#include "TOHOKU_gs.hpp"
#include <library/utilities/macros.hpp>

TohokuGs::TohokuGs(SimulationConfiguration* config, int gs_id)
  :GroundStation(config, gs_id)
{
  Initialize(config, gs_id);
}

TohokuGs::~TohokuGs()
{
}
