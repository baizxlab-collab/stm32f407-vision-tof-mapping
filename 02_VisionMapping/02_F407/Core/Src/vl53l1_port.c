#include "vl53l1_port.h"

#include "i2c.h"
#include "mapping_config.h"
#include "vl53l1_api.h"
#include "vl53l1_platform.h"

#include <string.h>

#define TOF_I2C_ADDRESS_SHIFTED  0x52U
#define TOF_TIMING_BUDGET_US     50000U
#define TOF_PERIOD_MS               60U

static VL53L1_Dev_t tof_device;
static VL53L1_RangingMeasurementData_t tof_measurement;
static uint8_t discard_first_result;

HAL_StatusTypeDef ToF_Init(void)
{
  VL53L1_Error status;
  memset(&tof_device, 0, sizeof(tof_device));
  memset(&tof_measurement, 0, sizeof(tof_measurement));
  tof_device.I2cDevAddr = TOF_I2C_ADDRESS_SHIFTED;
  tof_device.comms_type = 1U;
  tof_device.comms_speed_khz = 400U;
  tof_device.new_data_ready_poll_duration_ms = 1U;
  tof_device.I2cHandle = &hi2c1;

  /* 使用 ST 官方 VL53L1 Core；初始化为长距离模式和 50 ms 测量预算。 */
  status = VL53L1_WaitDeviceBooted(&tof_device);
  if (status != VL53L1_ERROR_NONE) return HAL_ERROR;
  status = VL53L1_DataInit(&tof_device);
  if (status != VL53L1_ERROR_NONE) return HAL_ERROR;
  status = VL53L1_StaticInit(&tof_device);
  if (status != VL53L1_ERROR_NONE) return HAL_ERROR;
  status = VL53L1_SetDistanceMode(&tof_device, VL53L1_DISTANCEMODE_LONG);
  if (status != VL53L1_ERROR_NONE) return HAL_ERROR;
  status = VL53L1_SetMeasurementTimingBudgetMicroSeconds(&tof_device, TOF_TIMING_BUDGET_US);
  if (status != VL53L1_ERROR_NONE) return HAL_ERROR;
  status = VL53L1_SetInterMeasurementPeriodMilliSeconds(&tof_device, TOF_PERIOD_MS);
  if (status != VL53L1_ERROR_NONE) return HAL_ERROR;
  return HAL_OK;
}

HAL_StatusTypeDef ToF_StopMeasurement(void)
{
  return (VL53L1_StopMeasurement(&tof_device) == VL53L1_ERROR_NONE) ?
         HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef ToF_StartFreshMeasurement(void)
{
  if (ToF_StopMeasurement() != HAL_OK) return HAL_ERROR;
  /* 重新启动的第一帧可能尚未完成相位/回绕检查，先丢弃一帧。 */
  discard_first_result = 1U;
  return (VL53L1_StartMeasurement(&tof_device) == VL53L1_ERROR_NONE) ?
         HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef ToF_StartContinuousMeasurement(void)
{
  /* 初次启动仍丢弃一帧；后续只读结果并清中断，不再Stop/Start。 */
  return ToF_StartFreshMeasurement();
}

uint8_t ToF_IsDataReady(void)
{
  uint8_t ready = 0U;
  if (VL53L1_GetMeasurementDataReady(&tof_device, &ready) != VL53L1_ERROR_NONE)
  {
    return 0U;
  }
  if (ready != 0U && discard_first_result != 0U)
  {
    if (VL53L1_GetRangingMeasurementData(&tof_device, &tof_measurement) != VL53L1_ERROR_NONE)
      return 0U;
    if (VL53L1_ClearInterruptAndStartMeasurement(&tof_device) != VL53L1_ERROR_NONE)
      return 0U;
    discard_first_result = 0U;
    return 0U;
  }
  return ready;
}

static uint8_t read_distance(uint16_t *distance_mm, uint8_t continuous)
{
  VL53L1_Error status;
  uint8_t valid;
  int32_t corrected_mm;

  if (distance_mm == NULL) return 0U;
  status = VL53L1_GetRangingMeasurementData(&tof_device, &tof_measurement);
  /* 只接受 RangeStatus=0 的有效回波；扫描时停止，跟踪时继续下一次测量。 */
  valid = (status == VL53L1_ERROR_NONE && tof_measurement.RangeStatus == 0U) ? 1U : 0U;
  if (valid != 0U)
  {
    /* 在转uint16_t前做有符号修正和量程判断，防止减20mm后负值回绕。
     * 此处只修正一次，OLED显示和扫描地图共用同一距离。 */
    corrected_mm = (int32_t)tof_measurement.RangeMilliMeter + TOF_DISTANCE_CORRECTION_MM;
    if (tof_measurement.RangeMilliMeter > 0 &&
        corrected_mm >= (int32_t)MAP_MIN_VALID_RANGE_MM &&
        corrected_mm <= (int32_t)MAP_MAX_VALID_RANGE_MM)
      *distance_mm = (uint16_t)corrected_mm;
    else valid = 0U;
  }
  status = continuous ? VL53L1_ClearInterruptAndStartMeasurement(&tof_device) :
                        VL53L1_StopMeasurement(&tof_device);
  if (status != VL53L1_ERROR_NONE)
  {
    return 0U;
  }
  return valid;
}

uint8_t ToF_ReadDistance(uint16_t *distance_mm)
{
  return read_distance(distance_mm, 0U);
}

uint8_t ToF_ReadContinuousDistance(uint16_t *distance_mm)
{
  return read_distance(distance_mm, 1U);
}
