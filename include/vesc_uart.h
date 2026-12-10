#pragma once

#include <Arduino.h>
#include "board_config.h"
#include "dash_types.h"

enum VescSyncStatus {
    SYNC_IDLE = 0,
    SYNC_REQUESTED,
    SYNC_SUCCESS,
    SYNC_FAILED
};

class VescHandler {
public:
    VescHandler();
    void begin();
    void update(DashTelemetry &telemetry);

    // Manual simulation throttle override
    void setSimThrottle(float pct);
    float getSimThrottle() const { return _sim_throttle; }

    // Configuration
    void setMotorPolePairs(int poles) { _pole_pairs = poles; }
    void setWheelDiameterMm(float mm) { _wheel_diameter_mm = mm; }
    void setGearRatio(float ratio) { _gear_ratio = ratio; }

    // Transparent USB CDC <-> UART Bridge for VESC Tool
    void enterBridgeMode(bool flush_serial = true);
    void exitBridgeMode();
    bool checkAutoUsbBridge();
    bool isBridgeActive() const { return _bridge_active || _wifi_bridge_active; }
    bool isUsbBridgeActive() const { return _bridge_active; }
    void updateBridge();
    void updateUsbBridge();
    uint32_t getBridgePcToVescBytes() const { return _bridge_pc_to_vesc; }
    uint32_t getBridgeVescToPcBytes() const { return _bridge_vesc_to_pc; }
    int getActiveRxPin() const;
    int getActiveTxPin() const;
    bool isUartPolarityLocked() const { return _uart_polarity_locked; }

    // Transparent Wireless Wi-Fi TCP <-> UART Bridge for VESC Tool
    void enterWifiBridgeMode();
    void exitWifiBridgeMode();
    bool isWifiBridgeActive() const { return _wifi_bridge_active; }
    bool isWifiClientConnected() const { return _wifi_client_connected; }
    const char *getWifiClientIp() const { return _wifi_client_ip; }
    uint32_t getBridgeWifiToVescBytes() const { return _bridge_wifi_to_vesc; }
    uint32_t getBridgeVescToWifiBytes() const { return _bridge_vesc_to_wifi; }
    void updateWifiBridge();

    // On-Demand Settings Pull from VESC Controller
    void requestMcconf();
    VescSyncStatus getSyncStatus() const { return _sync_status; }
    uint32_t getSyncTimeMs() const { return _sync_ms; }
    void resetSyncStatus() { _sync_status = SYNC_IDLE; }

private:
    void runSimulation(DashTelemetry &telemetry);
    void pollRealVesc(DashTelemetry &telemetry);
    void sendVescGetValues();
    void sendVescGetDecodedAdc();
    bool parseVescPacket(uint8_t *buffer, size_t len, DashTelemetry &telemetry);
    void applyUartPolarity(bool swapped);
    void recordBridgeRequest(const uint8_t *buf, size_t len);
    void maybeFlipBridgePolarity();

    // Telemetry & Ebike Physics Parameters
    int _pole_pairs;            // Standard ebike hub motor: usually 15 or 23 pole pairs
    float _wheel_diameter_mm;   // e.g., 26" wheel ~ 660mm, 20" ~ 500mm
    float _gear_ratio;          // 1.0 for direct-drive hub, or gear reduction ratio

    // Simulation Engine State
    float _sim_throttle;
    float _target_speed;
    float _target_rpm;
    uint32_t _last_poll_ms;
    uint32_t _sim_last_update_ms;

    // USB Bridge State
    bool     _bridge_active;
    uint32_t _bridge_pc_to_vesc;
    uint32_t _bridge_vesc_to_pc;

    // Wi-Fi Bridge State
    bool     _wifi_bridge_active;
    bool     _wifi_client_connected;
    char     _wifi_client_ip[24];
    uint32_t _bridge_wifi_to_vesc;
    uint32_t _bridge_vesc_to_wifi;

    // Configuration Pull State
    VescSyncStatus _sync_status;
    uint32_t       _mcconf_req_ms;
    uint32_t       _sync_ms;

    // UART Auto-Polarity & Bridge Recovery State
    bool     _uart_swapped;
    bool     _uart_polarity_locked;
    uint32_t _last_polarity_flip_ms;
    uint32_t _bridge_last_req_ms;
    uint8_t  _bridge_last_req_buf[64];
    size_t   _bridge_last_req_len;
};

extern VescHandler Vesc;
