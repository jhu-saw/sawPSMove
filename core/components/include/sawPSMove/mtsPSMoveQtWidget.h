// SPDX-License-Identifier: MIT
// Copyright (c) 2025 Johns Hopkins University

// Authors: Aravind S Kumar, Anton Deguet
// Created on: 2025-08-19

#pragma once

#ifndef _mtsPSMoveQtWidget_h
#define _mtsPSMoveQtWidget_h

#include <cisstMultiTask/mtsComponent.h>
#include <cisstMultiTask/mtsFunctionRead.h>
#include <cisstMultiTask/mtsFunctionWrite.h>
#include <cisstParameterTypes/prmPositionCartesianGet.h>

#include <QWidget>

class mtsInterfaceRequired;
class QLabel;
class QDoubleSpinBox;
class QPushButton;
class mtsIntervalStatisticsQtWidget;
class mtsMessageQtWidget;
class prmPositionCartesianGetQtWidget;
class prmOperatingStateQtWidget;

// Always include last
#include <sawPSMove/sawPSMoveQtExport.h>

class CISST_EXPORT mtsPSMoveQtWidget: public QWidget, public mtsComponent
{
    Q_OBJECT;
    CMN_DECLARE_SERVICES(CMN_NO_DYNAMIC_CREATION, CMN_LOG_LOD_RUN_ERROR);

public:
    mtsPSMoveQtWidget(const std::string &name, QWidget *parent = nullptr);
    ~mtsPSMoveQtWidget() override;

    void Configure(const std::string &) override {}
    void Startup(void) override;
    void Cleanup(void) override;

private Q_SLOTS:
    void OnTimer();
    void OnSetLED();
    void OnRumbleChanged(double v);
    void OnResetOrientation();

private:

    mtsInterfaceRequired * m_controller_interface = nullptr;

	struct {
        mtsFunctionRead period_statistics;
        mtsFunctionRead measured_cp;
        mtsFunctionRead measured_cp_local;
        mtsFunctionRead get_buttons;
        mtsFunctionRead trigger;
        mtsFunctionRead battery;
        mtsFunctionWrite set_LED;
        mtsFunctionWrite rumble;
        mtsFunctionVoid  reset_orientation;
	} controller;

    // UI
    QTimer *Timer{nullptr};
    QLabel *Buttons{nullptr};
    QLabel *Trigger{nullptr};
    QLabel *Battery{nullptr};
    QDoubleSpinBox *Rumble{nullptr};
    QDoubleSpinBox *LED_R{nullptr};
    QDoubleSpinBox *LED_G{nullptr};
    QDoubleSpinBox *LED_B{nullptr};
    QPushButton *LED_Set{nullptr};
    QPushButton *ResetOri{nullptr};

    mtsIntervalStatisticsQtWidget * QMIntervalStatistics = nullptr;
    prmOperatingStateQtWidget * QPOState = nullptr;
    mtsMessageQtWidget * QMMessage = nullptr;
    prmPositionCartesianGetQtWidget * QPCGWidget = nullptr;
    prmPositionCartesianGetQtWidget * QPCGLocalWidget = nullptr;

};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsPSMoveQtWidget);

#endif // _mtsPSMoveQtWidget_h
