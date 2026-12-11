# GT6606 xunhuan Qt fullscreen
QT += core gui widgets
TARGET = xunhuan_gt6606
TEMPLATE = app
CONFIG += c++11
CONFIG -= app_bundle

DEFINES += BOARD_GT6606 BOARD_WIDTH=1280 BOARD_HEIGHT=800
DEFINES += RTU_DEVICE XUNHUAN_QT_APP
DEFINES += _POSIX_C_SOURCE=200809L _GNU_SOURCE

INCLUDEPATH += \
    $$PWD/Include \
    $$PWD/xunhuan \
    $$PWD/xunhuan_ui \
    $$PWD/main

SOURCES += \
    xunhuan_ui/xunhuan_main.cpp \
    xunhuan_ui/xunhuan_mainwindow.cpp \
    xunhuan_ui/numeric_keypad.cpp \
    xunhuan_ui/section_view.cpp \
    xunhuan_ui/board_buzzer.cpp \
    xunhuan_ui/board_display.cpp \
    xunhuan_ui/board_geometry.cpp \
    xunhuan_ui/button_beep_filter.cpp \
    xunhuan_ui/screen_idle_filter.cpp \
    xunhuan/xunhuan_ui_bridge.c \
    main/main.c \
    Source/AMPSTechMotor.c \
    Source/Coulomb.c \
    Source/CRC.c \
    Source/dacai.c \
    Source/deepth_temp.c \
    Source/Delta_Motor.c \
    Source/dma_5213.c \
    Source/Doppler.c \
    Source/dtudata_proc.c \
    Source/Encoder.c \
    Source/flow_report.c \
    Source/lingkuai_adcp.c \
    Source/LinkList.c \
    Source/log.c \
    Source/MeasurementDataStore.c \
    Source/MeasureStateMachine.c \
    Source/Radar_Speed.c \
    Source/RDI_ADCP.c \
    Source/record_data.c \
    Source/Relay.c \
    Source/ringfifo.c \
    Source/rtu_direct_tcp.c \
    Source/sediment.c \
    Source/send_queue.c \
    Source/sensor_proc.c \
    Source/sichuan_ams.c \
    Source/sichuan_ams_link.c \
    Source/sichuan_ams_report.c \
    Source/sichuan_center_modbus.c \
    Source/sichuan_history.c \
    Source/simple_measure.c \
    Source/SL651_2014.c \
    Source/smoothmonitor.c \
    Source/Sysinit.c \
    Source/task_queue.c \
    Source/tcp_interface.c \
    Source/tcpDataProc.c \
    Source/timer_manager.c \
    Source/traditional_rotator.c \
    Source/UartProcess.c \
    Source/UM982.c \
    Source/WaterLevel.c \
    Source/WebSeriver.c \
    Source/zigbee_Data_proc.c

HEADERS += \
    xunhuan/XunhuanApp.h \
    xunhuan/xunhuan_ui_bridge.h \
    xunhuan_ui/xunhuan_mainwindow.h \
    xunhuan_ui/numeric_keypad.h \
    xunhuan_ui/section_view.h \
    xunhuan_ui/board_buzzer.h \
    xunhuan_ui/board_display.h \
    xunhuan_ui/board_geometry.h \
    xunhuan_ui/button_beep_filter.h \
    xunhuan_ui/screen_idle_filter.h

# 与三家店工程一致：压制历史 C 代码噪声告警，避免淹没真实错误
# （unused-parameter / sign-compare / missing-field-initializers / type-limits 等）
WARN_QUIET = -Wno-unused-parameter -Wno-sign-compare -Wno-missing-field-initializers \
    -Wno-type-limits -Wno-unused-variable -Wno-unused-but-set-variable \
    -Wno-unused-function -Wno-missing-braces
QMAKE_CFLAGS += -std=c11 -Wall $$WARN_QUIET
QMAKE_CXXFLAGS += -Wall $$WARN_QUIET
LIBS += -lpthread -lm -lrt
