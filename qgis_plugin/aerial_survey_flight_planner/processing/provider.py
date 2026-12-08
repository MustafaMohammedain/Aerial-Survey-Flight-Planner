# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""QGIS Processing provider for Aerial Survey Flight Planner."""

from qgis.core import QgsProcessingProvider

from ..core import APP_NAME, PROVIDER_ID, __version__
from ..ui.compat import plugin_icon
from .algorithm import PlanSurveyMissionAlgorithm


class AerialSurveyFlightPlannerProvider(QgsProcessingProvider):
    """Registers Aerial Survey Flight Planner algorithms in the QGIS Processing Toolbox."""

    def id(self):
        return PROVIDER_ID

    def name(self):
        return APP_NAME

    def longName(self):
        return f"{APP_NAME} ({__version__})"

    def icon(self):
        ic = plugin_icon()
        return ic if not ic.isNull() else super().icon()

    def loadAlgorithms(self):
        self.addAlgorithm(PlanSurveyMissionAlgorithm())
