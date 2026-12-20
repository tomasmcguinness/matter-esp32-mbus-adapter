#pragma once

#include <stdint.h>

// Manufacturer-specific "Heat Meter" cluster carrying the full meter dataset at
// higher precision than the standard Flow Measurement cluster (which is only a
// uint16 in 0.1 m^3/h). It is added to the standard Flow Sensor endpoint, so
// there is no custom device type. The cluster ID uses the upper-16-bits
// manufacturer prefix; 0xFFF1 is a Matter *test* vendor id. Replace 0xFFF1 with
// your allocated Vendor ID before shipping a real product.
#define HEAT_METER_VENDOR_PREFIX     0xFFF1u
#define HEAT_METER_CLUSTER_ID        0xFFF1FC01u

// Attribute IDs within the Heat Meter cluster.
#define HM_ATTR_FLOW_ID            0x0000u  // int32,  l/h
#define HM_ATTR_FLOW_TEMP_ID       0x0001u  // int32,  0.01 degC
#define HM_ATTR_RETURN_TEMP_ID     0x0002u  // int32,  0.01 degC
#define HM_ATTR_POWER_ID           0x0003u  // int64,  mW
