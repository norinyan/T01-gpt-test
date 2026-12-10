COMPOSE := docker compose -f docker/compose.yaml
ROBOT_TYPE ?= T01PA001
SIM_MODE ?= ideal
GUI ?= false
RVIZ ?= false

.PHONY: help image up down shell sim-build sim control-plot
help:
	@printf '%s\n' 'make image | up | down | shell | sim-build' \
	  'make sim ROBOT_TYPE=T01PA002 SIM_MODE=response [GUI=true RVIZ=true]' \
	  'make control-plot ROBOT_ROS_DOMAIN_ID=<robot-domain>'

image:
	$(COMPOSE) build

up:
	$(COMPOSE) up -d

down:
	$(COMPOSE) down

shell:
	$(COMPOSE) exec dev bash

sim-build:
	$(COMPOSE) exec -T dev bash docker/build-sim.sh

sim: sim-build
	$(COMPOSE) exec dev bash -c 'source docker/sim-env.sh && exec ros2 launch sim_bringup sim.launch.py "robot_type:=$$1" "sim_mode:=$$2" "gui:=$$3" "rviz:=$$4"' bash "$(ROBOT_TYPE)" "$(SIM_MODE)" "$(GUI)" "$(RVIZ)"

control-plot: sim-build
	@test -n "$(ROBOT_ROS_DOMAIN_ID)" || { printf '请指定 ROBOT_ROS_DOMAIN_ID 为实车的 ROS 域。\n' >&2; exit 2; }
	$(COMPOSE) exec -e ROS_DOMAIN_ID="$(ROBOT_ROS_DOMAIN_ID)" -e ROS_LOCALHOST_ONLY=0 dev bash -c 'source docker/sim-env.sh && exec ros2 launch sim_bringup control_plot.launch.py'
