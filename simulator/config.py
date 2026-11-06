"""Shared timings and geometry. Cell size matches the lidar grids in maps/."""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MAPS_DIR = ROOT / "maps"

CELL_M = 0.1
WHEELBASE_M = 0.16
STEER_LIMIT_RAD = 0.5
ROBOT_RADIUS_M = 0.10
BODY_RADIUS_M = 0.08
# Drawn hull: 0.28 m long, 0.16 m wide. The pose sits 40% of the length ahead of the rear edge.
BODY_LENGTH_M = 0.28
BODY_WIDTH_M = 0.16
BODY_REAR_M = 0.4 * BODY_LENGTH_M
V_MAX = 5.0
V_MIN = -5.0

PHYSICS_DT = 0.01
PLAN_PERIOD = 0.1
MPPI_DT = 0.05
MPPI_HORIZON = 4.0
MPPI_SAMPLES = 10000
MPPI_DEVICE = "cuda:0"
# Last plans mixed into the command. Newer plans keep weight 1, each older one is multiplied by λ.
ENSEMBLE_K = 20
ENSEMBLE_LAMBDA = 0.5

HOST = "0.0.0.0"
PORT = 5551
