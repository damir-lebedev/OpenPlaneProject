#pragma once
#include <stdint.h>

#include "config/Config.h"
#include "hal/IUartPort.h"

// ============================================================
// 117 · Линия приёмника: инверсия и полудуплекс (как serialrx_inverted и
// serialrx_halfduplex у BF).
//
// У каждого протокола своя «родная» полярность: SBUS и FPort — инвертированы,
// остальные — прямые. serialrx_inverted = ON — наоборот: SBUS/FPort с
// неинвертированной площадки приёмника (R-XSR, XM+ «uninverted»), CRSF —
// через инвертор. serialrx_halfduplex = ON — один провод на ножке TX в обе
// стороны (FPort, часть приёмников CRSF).
//
// Чем инвертировать — решает planRxLine():
//  - у H743 (и ESP32) инверсия есть в самом UART (RXINV/TXINV);
//  - у F405 её нет: если на этом UART у платы есть ножка внешнего
//    инвертора (OPB_UARTn_INVERTER, как INVERTER_PIN_UARTn у BF), она
//    включается — инвертор стоит только на входе RX, для полудуплекса не
//    годится; ножки нет — линия открывается как есть (у многих F405
//    площадка SBUS уже идёт через постоянный инвертор), а консоль подсказывает.
// ============================================================

namespace rc
{
    // Родная полярность протокола.
    inline bool nativelyInverted(Config::RxProtocol p)
    {
        return p == Config::RxProtocol::SBUS || p == Config::RxProtocol::FPORT;
    }

    // Формат кадра UART для протокола с учётом serialrx_inverted.
    inline UartFormat rxFormat(Config::RxProtocol p, bool invertedSetting)
    {
        const bool inverted = nativelyInverted(p) != invertedSetting;
        if (p == Config::RxProtocol::SBUS) return inverted ? UartFormat::SBUS_8E2_INVERTED : UartFormat::SBUS_8E2;
        return inverted ? UartFormat::INVERTED_8N1 : UartFormat::STANDARD_8N1;
    }

    inline bool formatInverted(UartFormat f)
    {
        return f == UartFormat::SBUS_8E2_INVERTED || f == UartFormat::INVERTED_8N1;
    }

    inline bool formatParity(UartFormat f)
    {
        return f == UartFormat::SBUS_8E2_INVERTED || f == UartFormat::SBUS_8E2;
    }

    struct RxLinePlan
    {
        bool internalInvert = false;   // RXINV/TXINV самого UART
        bool inverterPinOn = false;    // ножка внешнего инвертора — в 1
        bool invertIgnored = false;    // инверсия нужна, но сделать нечем (подсказка в консоли)
    };

    // internalInvert — UART умеет инвертировать сам; hasInverterPin — у этого
    // UART на плате есть управляемый инвертор входа RX.
    inline RxLinePlan planRxLine(bool inverted, bool halfDuplex, bool internalInvert, bool hasInverterPin)
    {
        RxLinePlan plan;
        if (!inverted) return plan;
        if (internalInvert) plan.internalInvert = true;
        else if (hasInverterPin && !halfDuplex) plan.inverterPinOn = true;
        else plan.invertIgnored = true;
        return plan;
    }
}
