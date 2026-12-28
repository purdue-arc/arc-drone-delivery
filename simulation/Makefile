# Makefile (lives in simulation/; run make from this folder)
# ----------------------------------------------------------------------------
# Docker side of the simulation: the flight software's stack (xrce_agent,
# mission) plus the simulation-only services in docker/docker-compose.yml.
# PX4 SITL and Gazebo run on the host: see docs/px4_autopilot.md.
#
#   make build               # build the arc-drone:jazzy image
#   make up                  # start the stack against PX4 SITL (Gazebo Classic)
#   make up-gz               # same, against Gazebo Harmonic (gz/run_sitl.sh)
#   make teleop              # WASD keyboard control (px4_offboard)
#   make down                # stop everything, simulation services included
#   make logs SVC=mission    # tail logs for one service
#   make ps                  # list running containers
#   make check-lidar-mount   # check the lidar pose agrees everywhere
#
# Mission commands (start, abort, state, topics, ...) belong to the flight
# software: run them from flight_software/. Both folders use the Docker
# Compose project `arc-drone`, so they reach the same containers.
# ----------------------------------------------------------------------------

COMPOSE := docker compose -f docker/docker-compose.yml

# The simulation services read the flight software's settings (ROS_DOMAIN_ID,
# RMW_IMPLEMENTATION, ...) when it has a docker/.env.
FS_ENV := ../flight_software/docker/.env
ifneq ($(wildcard $(FS_ENV)),)
COMPOSE += --env-file $(FS_ENV)
endif

SVC ?= mission

.PHONY: help
help:
	@echo "arc-drone-delivery simulation — Docker workflow"
	@echo ""
	@echo "  make build              Build arc-drone:jazzy image"
	@echo "  make up                 Start the stack against PX4 SITL (Gazebo Classic)"
	@echo "  make up-gz              Same, against Gazebo Harmonic, plus gz_lidar"
	@echo "  make teleop             WASD keyboard control (px4_offboard)"
	@echo "  make down               Stop everything"
	@echo "  make logs SVC=mission   Tail one service (xrce_agent|mission|gz_lidar|offboard)"
	@echo "  make ps                 List running containers"
	@echo "  make check-lidar-mount  Check the lidar pose agrees everywhere"
	@echo ""
	@echo "Fly it from flight_software/: make start, make abort, make state"

.PHONY: build
build:
	$(COMPOSE) build --build-arg USER_UID=$$(id -u) --build-arg USER_GID=$$(id -g)

.PHONY: up
up:
	@echo "==> Starting arc-drone against PX4 SITL"
	@echo "    Make sure PX4 SITL (Gazebo Classic) is already running on the host:"
	@echo "    cd simulation/PX4-Autopilot && \\"
	@echo "      PX4_SITL_WORLD=apriltag_landing make px4_sitl gazebo-classic_typhoon_h480"
	$(COMPOSE) up -d
	@echo ""
	@echo "Watch mission:    make logs SVC=mission"
	@echo "Fly it:           cd ../flight_software && make start"
	@echo "Stop everything:  make down"

# Same stack against Gazebo Harmonic, plus the in-container lidar bridge
# (the `gz` profile). PX4 + Harmonic run on the host via gz/run_sitl.sh.
.PHONY: up-gz
up-gz:
	@echo "==> Starting arc-drone against PX4 SITL (Gazebo Harmonic)"
	@echo "    Make sure PX4 SITL is already running on the host:"
	@echo "    gz/run_sitl.sh [apriltag_landing|purdue_campus]"
	$(COMPOSE) --profile gz up -d
	@echo ""
	@echo "Watch mission:    make logs SVC=mission"
	@echo "Watch lidar:      make logs SVC=gz_lidar"
	@echo "Fly it:           cd ../flight_software && make start"
	@echo "Stop everything:  make down"

# Starts the velocity_control FSM, then opens the keyboard control inside
# it. The first start builds px4_offboard as well as the flight software,
# so it takes a few minutes; teleop waits for that build.
.PHONY: teleop
teleop:
	$(COMPOSE) --profile wasd up -d offboard
	@echo "==> Waiting for the offboard container's build..."
	@for i in $$(seq 120); do \
		$(COMPOSE) exec offboard test -f /home/arc/build_ws/install/px4_offboard/share/px4_offboard/package.xml 2>/dev/null && exit 0; \
		sleep 5; \
	done; \
	echo "Not built after 10 minutes. See: make logs SVC=offboard" >&2; exit 1
	$(COMPOSE) exec offboard bash -c \
		'source /home/arc/build_ws/install/setup.bash && ros2 run px4_offboard control'

# --profile '*' so profile-gated services (gz_lidar, offboard) stop too; without it
# `down` leaves them running.
.PHONY: down
down:
	$(COMPOSE) --profile '*' down

.PHONY: logs
logs:
	$(COMPOSE) --profile '*' logs -f $(SVC)

.PHONY: ps
ps:
	$(COMPOSE) --profile '*' ps

.PHONY: check-lidar-mount
check-lidar-mount:
	python3 scripts/check_lidar_mount.py
