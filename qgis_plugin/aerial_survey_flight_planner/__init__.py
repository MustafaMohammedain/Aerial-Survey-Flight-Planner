# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""QGIS plugin entry point (required by QGIS Plugin Manager)."""


def classFactory(iface):
    from .plugin import AerialSurveyFlightPlannerPlugin

    return AerialSurveyFlightPlannerPlugin(iface)
