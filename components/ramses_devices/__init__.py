import re

import esphome.codegen as cg
import esphome.config_validation as cv

CODEOWNERS = ["@wlcrs"]
DEPENDENCIES = ["ramses_esp"]

ramses_devices_ns = cg.esphome_ns.namespace("ramses_devices")
ramses_esp_ns = cg.esphome_ns.namespace("ramses_esp")

RamsesESPComponent = ramses_esp_ns.class_("RamsesESPComponent", cg.Component)
RamsesEntityBase = ramses_devices_ns.class_("RamsesEntityBase")

CONF_RAMSES_ESP_ID = "ramses_esp_id"
CONF_DEVICE_ADDRESS = "device_address"
CONF_CONTROLLER_ADDRESS = "controller_address"
CONF_RAMSES_ADDRESS = "ramses_address"
CONF_ZONE_INDEX = "zone_index"
CONF_RELAY_INDEX = "relay_index"

_ADDRESS_RE = re.compile(r"^\d{2}:\d{6}$")


def validate_ramses_address(value):
    """Validate a RAMSES II device address such as 13:193551."""
    value = cv.string_strict(value).strip()
    if not _ADDRESS_RE.match(value):
        raise cv.Invalid(f"'{value}' is not a RAMSES address (expected NN:NNNNNN)")
    return value


CONFIG_SCHEMA = cv.Schema({})
