/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#pragma once

namespace robocar
{
    // status
    const int STATUS_NONE = 0;
    const int STATUS_OK = 1;
    const int STATUS_WARNING = 2;
    const int STATUS_ERROR = 3;
    const int STATUS_TIMEOUT = 4;
    const int STATUS_ENABLED = 5;
    const int STATUS_DISABLED = 6;
    // planner state
    const int STATE_STANDBY = 0;
    const int STATE_DRIVE = 1;
    const int STATE_KEEP_DIST = 2;
    // object type
    const int OBJ_NONE = 0;
    const int OBJ_OBSTACLE = 1;
    const int OBJ_VIRTUAL = 2;
    const int OBJ_TFL_NONE = 3;
    const int OBJ_TFL_GREEN = 4;
    const int OBJ_TFL_YELLOW = 5;
    const int OBJ_TFL_RED = 6;
    const int OBJ_VEHICLE = 7;
    const int OBJ_PEDESTRIAN = 8;
    // actuation override mode
    const int ACT_OVERRIDE_NONE = 0;
    const int ACT_OVERRIDE_PARTIAL = 1;
    const int ACT_OVERRIDE_FULL = 2;
}