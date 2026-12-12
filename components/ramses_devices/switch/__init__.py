import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import binary_sensor, number, switch
from esphome.const import CONF_STEP

from .. import (
    CONF_CONTROLLER_ADDRESS,
    CONF_DEVICE_ADDRESS,
    CONF_RAMSES_ADDRESS,
    CONF_RAMSES_ESP_ID,
    CONF_RELAY_INDEX,
    RamsesEntityBase,
    RamsesESPComponent,
    ramses_devices_ns,
    validate_ramses_address,
)

AUTO_LOAD = ["ramses_devices", "binary_sensor", "number"]
DEPENDENCIES = ["ramses_esp"]

CONF_TYPE = "type"
CONF_ON_DEMAND = "on_demand"
CONF_KEEP_ALIVE_INTERVAL = "keep_alive_interval"
CONF_BURST_COUNT = "burst_count"
CONF_BURST_INTERVAL = "burst_interval"
CONF_YIELD_TO_CONTROLLER = "yield_to_controller"
CONF_CONTROLLER_TIMEOUT = "controller_timeout"
CONF_CONTROLLER_ACTIVE = "controller_active"
CONF_DEMAND = "demand"

TYPE_RELAY_DEMAND = "relay_demand"

RamsesRelaySwitch = ramses_devices_ns.class_(
    "RamsesRelaySwitch", switch.Switch, cg.Component, RamsesEntityBase
)
RamsesRelayDemandNumber = ramses_devices_ns.class_(
    "RamsesRelayDemandNumber", number.Number
)


def _validate_burst(config):
    burst_span = config[CONF_BURST_INTERVAL].total_milliseconds * (
        config[CONF_BURST_COUNT] - 1
    )
    if burst_span >= config[CONF_KEEP_ALIVE_INTERVAL].total_milliseconds:
        raise cv.Invalid(
            f"{CONF_BURST_COUNT} x {CONF_BURST_INTERVAL} must fit inside "
            f"{CONF_KEEP_ALIVE_INTERVAL}"
        )
    return config


CONFIG_SCHEMA = cv.All(
    switch.switch_schema(RamsesRelaySwitch)
    .extend(
        {
            cv.GenerateID(CONF_RAMSES_ESP_ID): cv.use_id(RamsesESPComponent),
            cv.Optional(CONF_TYPE, default=TYPE_RELAY_DEMAND): cv.one_of(
                TYPE_RELAY_DEMAND, lower=True
            ),
            # The address the relay is bound to; packets are sent as this.
            cv.Required(CONF_CONTROLLER_ADDRESS): validate_ramses_address,
            # The relay itself (informational; used for logging/discovery).
            cv.Optional(CONF_DEVICE_ADDRESS): validate_ramses_address,
            cv.Optional(CONF_RAMSES_ADDRESS): validate_ramses_address,
            cv.Optional(CONF_RELAY_INDEX, default=0): cv.int_range(min=0, max=255),
            cv.Optional(CONF_ON_DEMAND, default="100%"): cv.All(
                cv.percentage, cv.Range(min=0.005, max=1.0)
            ),
            cv.Optional(
                CONF_KEEP_ALIVE_INTERVAL, default="10min"
            ): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_BURST_COUNT, default=3): cv.int_range(min=1, max=20),
            cv.Optional(
                CONF_BURST_INTERVAL, default="1s"
            ): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_YIELD_TO_CONTROLLER, default=True): cv.boolean,
            cv.Optional(
                CONF_CONTROLLER_TIMEOUT, default="25min"
            ): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_CONTROLLER_ACTIVE): binary_sensor.binary_sensor_schema(
                device_class="connectivity",
                entity_category="diagnostic",
            ),
            # Optional percentage control sharing the switch's sender.
            cv.Optional(CONF_DEMAND): number.number_schema(
                RamsesRelayDemandNumber,
                icon="mdi:fire",
                unit_of_measurement="%",
            ).extend(
                {
                    # BDR91 resolution is 0.5 % (raw 0-200).
                    cv.Optional(CONF_STEP, default=1.0): cv.All(
                        cv.positive_float, cv.Range(min=0.5, max=100.0)
                    ),
                }
            ),
        }
    )
    .extend(cv.COMPONENT_SCHEMA),
    _validate_burst,
)


async def to_code(config):
    var = await switch.new_switch(config)
    await cg.register_component(var, config)

    hub = await cg.get_variable(config[CONF_RAMSES_ESP_ID])
    cg.add(var.set_parent(hub))

    cg.add(var.set_controller_address(config[CONF_CONTROLLER_ADDRESS]))
    addr = config.get(CONF_DEVICE_ADDRESS) or config.get(CONF_RAMSES_ADDRESS)
    if addr is not None:
        cg.add(var.set_device_address(addr))

    cg.add(var.set_relay_index(config[CONF_RELAY_INDEX]))
    cg.add(var.set_on_demand(config[CONF_ON_DEMAND] * 100.0))
    cg.add(
        var.set_keep_alive_interval(
            config[CONF_KEEP_ALIVE_INTERVAL].total_milliseconds
        )
    )
    cg.add(var.set_burst_count(config[CONF_BURST_COUNT]))
    cg.add(var.set_burst_interval(config[CONF_BURST_INTERVAL].total_milliseconds))
    cg.add(var.set_yield_to_controller(config[CONF_YIELD_TO_CONTROLLER]))
    cg.add(
        var.set_controller_timeout(config[CONF_CONTROLLER_TIMEOUT].total_milliseconds)
    )

    if CONF_CONTROLLER_ACTIVE in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_CONTROLLER_ACTIVE])
        cg.add(var.set_controller_active_sensor(sens))

    if CONF_DEMAND in config:
        conf = config[CONF_DEMAND]
        num = await number.new_number(
            conf, min_value=0.0, max_value=100.0, step=conf[CONF_STEP]
        )
        cg.add(num.set_parent(var))
        cg.add(var.set_demand_number(num))
