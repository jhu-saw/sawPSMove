// SPDX-License-Identifier: MIT
// Copyright (c) 2025 Johns Hopkins University

// Authors: Aravind S Kumar, Anton Deguet
// Created on: 2025-08-19

// check if this module is build as a DLL
#ifdef sawPSMoveQt_EXPORTS
#define CISST_THIS_LIBRARY_AS_DLL
#endif

// include common defines
#include <cisstCommon/cmnExportMacros.h>

// avoid impact on other modules
#undef CISST_THIS_LIBRARY_AS_DLL
