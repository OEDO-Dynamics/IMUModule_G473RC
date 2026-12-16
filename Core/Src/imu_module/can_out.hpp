#pragma once
// 融合結果を FDCAN3 (PA8 = RX, PA15 = TX) から OpenIMU 335RI 互換の J1939 フレームで送る。
//   角速度 ARI  (PGN 61482): ID 0x0CF02A00 | SA、Pitch(Y) / Roll(X) / Yaw(Z) の順、1/128 deg/s、オフセット -250
//   加速度 ACCS (PGN 61485): ID 0x08F02D00 | SA、Y / X / Z の順、0.01 m/s^2、オフセット -320
// 形式は Aceinna OpenIMU 335RI の J1939 出力に合わせた (User Manual 7430-3321-01 を整理した資料による)。
// HAL の FDCAN ドライバはこのリポジトリに入っていないので、送信に必要なレジスタだけ直接操作する (RM0440)。
// 注意: .ioc では PA8 が GPIO 出力のまま。CubeMX で再生成すると gpio.c が PA8 を出力に戻し、
//       begin() までの間 CAN トランシーバの RXD とぶつかる。再生成するなら PA8 の設定を外すこと。
#include "calibration_data.hpp"
#include "main.h"
#include <algorithm>
#include <cmath>

namespace imu_module::can_out {

constexpr uint8_t SOURCE_ADDRESS = 0x89; // J1939 のソースアドレス。OpenIMU 335RI の既定は 0x80。同じバスの機器と重ならない値にする
constexpr uint32_t BITRATE = 250000;
constexpr uint32_t TQ_PER_BIT = 16; // 1 + 13 + 2 (サンプル点 87.5%)
static_assert(HSE_VALUE % (BITRATE * TQ_PER_BIT) == 0, "HSE からこのビットレートを作れない");

inline void begin() {
    __HAL_RCC_FDCAN_CONFIG(RCC_FDCANCLKSOURCE_HSE);
    __HAL_RCC_FDCAN_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {GPIO_PIN_8 | GPIO_PIN_15, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW, GPIO_AF11_FDCAN3};
    HAL_GPIO_Init(GPIOA, &gpio);

    FDCAN3->CCCR |= FDCAN_CCCR_INIT;
    while (!(FDCAN3->CCCR & FDCAN_CCCR_INIT)) {
    }
    FDCAN3->CCCR |= FDCAN_CCCR_CCE;
    FDCAN3->NBTP = (1U << FDCAN_NBTP_NSJW_Pos) | ((HSE_VALUE / (BITRATE * TQ_PER_BIT) - 1) << FDCAN_NBTP_NBRP_Pos) |
                   (12U << FDCAN_NBTP_NTSEG1_Pos) | (1U << FDCAN_NBTP_NTSEG2_Pos);
    FDCAN3->CCCR &= ~FDCAN_CCCR_INIT;
}

// 29bit ID の 8 バイトフレーム (16bit × 3 + 2 バイト) を送信キューに積む。待たないので割り込みから呼べる
inline void send(uint32_t id, const uint16_t v[3], uint8_t byte7, uint8_t byte8) {
    if (FDCAN3->CCCR & FDCAN_CCCR_INIT) {
        FDCAN3->CCCR &= ~FDCAN_CCCR_INIT; // バスオフになったら復帰させる
    }
    if (FDCAN3->TXFQS & FDCAN_TXFQS_TFQF) {
        FDCAN3->TXBCR = 7; // 誰も受け取らず詰まったら溜まった古いフレームを取り消し、次回から新しい値を積む
        return;
    }
    const uint32_t i = (FDCAN3->TXFQS & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos;
    // メッセージ RAM: 1 インスタンス 0x350 バイト (FDCAN3 は 3 番目)、送信バッファは先頭から 0x278、1 要素 72 バイト
    auto *e = reinterpret_cast<volatile uint32_t *>(SRAMCAN_BASE + 2 * 0x350 + 0x278 + i * 72);
    e[0] = (1U << 30) | id; // XTD
    e[1] = 8U << 16;        // DLC
    e[2] = v[0] | (uint32_t(v[1]) << 16);
    e[3] = v[2] | (uint32_t(byte7) << 16) | (uint32_t(byte8) << 24);
    FDCAN3->TXBAR = 1U << i;
}

inline uint16_t encode(float value, float offset, float lsb_per_unit, float raw_max) {
    return static_cast<uint16_t>(std::clamp(std::roundf((value - offset) * lsb_per_unit), 0.0f, raw_max));
}

// gyro [rad/s]、acc [m/s^2]
inline void send_imu(const Vector3f &gyro, const Vector3f &acc) {
    const float deg = 180.0f / 3.14159265f;
    const uint16_t rate[3] = {encode(gyro.y() * deg, -250, 128, 64255), encode(gyro.x() * deg, -250, 128, 64255),
                              encode(gyro.z() * deg, -250, 128, 64255)};
    const uint16_t accel[3] = {encode(acc.y(), -320, 100, 64000), encode(acc.x(), -320, 100, 64000),
                               encode(acc.z(), -320, 100, 64000)};
    send(0x0CF02A00 | SOURCE_ADDRESS, rate, 0xC0, 10); // FOM = 正常、レイテンシ 5ms (0.5ms/bit、平均区間の中心)
    send(0x08F02D00 | SOURCE_ADDRESS, accel, 0xC0, 0xFF);
}

} // namespace imu_module::can_out
