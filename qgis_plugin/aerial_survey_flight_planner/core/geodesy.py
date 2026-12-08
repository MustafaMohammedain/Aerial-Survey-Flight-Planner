# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""Geodetic primitives: ellipsoids, geodetic <-> ECEF, the 7-parameter
Helmert transformation, the transverse Mercator projection, and local tangent frames.

Plain Python floats (IEEE double) and the standard library only.
"""
import cmath
import math

ARCSEC = math.pi / (180.0 * 3600.0)


class Ellipsoid:
    def __init__(self, name, a, inv_f):
        self.name = name
        self.a = a
        self.inv_f = inv_f
        self.f = 1.0 / inv_f
        self.b = a * (1.0 - self.f)
        self.e2 = self.f * (2.0 - self.f)       # first eccentricity squared
        self.ep2 = self.e2 / (1.0 - self.e2)    # second eccentricity squared


def geodetic_to_ecef(lat, lon, h, ell):
    """Latitude/longitude (degrees) and ellipsoidal height (m) -> X, Y, Z (m)."""
    phi = math.radians(lat)
    lam = math.radians(lon)
    sin_phi = math.sin(phi)
    cos_phi = math.cos(phi)
    n = ell.a / math.sqrt(1.0 - ell.e2 * sin_phi * sin_phi)
    return ((n + h) * cos_phi * math.cos(lam),
            (n + h) * cos_phi * math.sin(lam),
            (n * (1.0 - ell.e2) + h) * sin_phi)


def ecef_to_geodetic(x, y, z, ell):
    """X, Y, Z (m) -> latitude, longitude (degrees), ellipsoidal height (m).

    Bowring's formula, iterated until it is exact to well below a nanometre
    for terrestrial points.
    """
    a, b, e2, ep2 = ell.a, ell.b, ell.e2, ell.ep2
    p = math.hypot(x, y)
    u = math.atan2(z * a, p * b)    # parametric latitude, first guess
    for _ in range(4):
        phi = math.atan2(z + ep2 * b * math.sin(u) ** 3, p - e2 * a * math.cos(u) ** 3)
        u = math.atan2((1.0 - ell.f) * math.sin(phi), math.cos(phi))
    sin_phi = math.sin(phi)
    h = p * math.cos(phi) + z * sin_phi - a * math.sqrt(1.0 - e2 * sin_phi * sin_phi)
    return math.degrees(phi), math.degrees(math.atan2(y, x)), h


class Helmert:
    """7-parameter similarity transformation (rotations about the geocentre),
    Coordinate Frame sign convention:

        X_target = T + (1 + ds) R X_source

    with the full rotation matrix R = R3(rz) R2(ry) R1(rx) (EPSG methods
    1132/1133/1140, PROJ helmert +exact); orthonormal, so R^-1 = R^T and
    inverse() is the exact inverse, not a sign reversal.
    """

    def __init__(self, tx, ty, tz, rx, ry, rz, ds_ppm):
        """Translations in metres, rotations in arc-seconds, scale difference in ppm."""
        self.t = (tx, ty, tz)
        self.m = 1.0 + ds_ppm * 1e-6
        rx, ry, rz = rx * ARCSEC, ry * ARCSEC, rz * ARCSEC
        cx, sx = math.cos(rx), math.sin(rx)
        cy, sy = math.cos(ry), math.sin(ry)
        cz, sz = math.cos(rz), math.sin(rz)
        self.r = ((cy * cz, cx * sz + sx * sy * cz, sx * sz - cx * sy * cz),
                  (-cy * sz, cx * cz - sx * sy * sz, sx * cz + cx * sy * sz),
                  (sy, -sx * cy, cx * cy))
        self.r_inv = tuple(zip(*self.r))

    def forward(self, x, y, z):
        (r00, r01, r02), (r10, r11, r12), (r20, r21, r22) = self.r
        tx, ty, tz = self.t
        m = self.m
        return (tx + m * (r00 * x + r01 * y + r02 * z),
                ty + m * (r10 * x + r11 * y + r12 * z),
                tz + m * (r20 * x + r21 * y + r22 * z))

    def inverse(self, x, y, z):
        (r00, r01, r02), (r10, r11, r12), (r20, r21, r22) = self.r_inv
        tx, ty, tz = self.t
        m = self.m
        dx, dy, dz = x - tx, y - ty, z - tz
        return ((r00 * dx + r01 * dy + r02 * dz) / m,
                (r10 * dx + r11 * dy + r12 * dz) / m,
                (r20 * dx + r21 * dy + r22 * dz) / m)


class TransverseMercator:
    """Transverse Mercator with latitude of origin 0 (UTM style).

    Krueger series to sixth order in n (Karney 2011, J. Geodesy 85:475-485):
    accurate to about 5 nm within 3900 km of the central meridian.
    """

    def __init__(self, ell, lon0, k0=0.9996, false_easting=500000.0, false_northing=0.0):
        self.ell = ell
        self.lon0 = lon0
        self.k0 = k0
        self.fe = false_easting
        self.fn = false_northing
        self.e = math.sqrt(ell.e2)
        n = ell.f / (2.0 - ell.f)
        rect_radius = ell.a / (1.0 + n) * (1.0 + n**2 / 4.0 + n**4 / 64.0 + n**6 / 256.0)
        self.k0_rect = k0 * rect_radius
        self.alpha = (
            n / 2 - 2 * n**2 / 3 + 5 * n**3 / 16 + 41 * n**4 / 180 - 127 * n**5 / 288 + 7891 * n**6 / 37800,
            13 * n**2 / 48 - 3 * n**3 / 5 + 557 * n**4 / 1440 + 281 * n**5 / 630 - 1983433 * n**6 / 1935360,
            61 * n**3 / 240 - 103 * n**4 / 140 + 15061 * n**5 / 26880 + 167603 * n**6 / 181440,
            49561 * n**4 / 161280 - 179 * n**5 / 168 + 6601661 * n**6 / 7257600,
            34729 * n**5 / 80640 - 3418889 * n**6 / 1995840,
            212378941 * n**6 / 319334400)
        self.beta = (
            n / 2 - 2 * n**2 / 3 + 37 * n**3 / 96 - n**4 / 360 - 81 * n**5 / 512 + 96199 * n**6 / 604800,
            n**2 / 48 + n**3 / 15 - 437 * n**4 / 1440 + 46 * n**5 / 105 - 1118711 * n**6 / 3870720,
            17 * n**3 / 480 - 37 * n**4 / 840 - 209 * n**5 / 4480 + 5569 * n**6 / 90720,
            4397 * n**4 / 161280 - 11 * n**5 / 504 - 830251 * n**6 / 7257600,
            4583 * n**5 / 161280 - 108847 * n**6 / 3991680,
            20648693 * n**6 / 638668800)

    def _tau_prime(self, tau):
        """tan(conformal latitude) from tan(geodetic latitude)."""
        e = self.e
        tau1 = math.hypot(1.0, tau)
        arg = max(-0.999999999999, min(0.999999999999, e * tau / tau1))
        sig = math.sinh(e * math.atanh(arg))
        return math.hypot(1.0, sig) * tau - sig * tau1

    def _zeta_prime(self, lat, lon):
        """Gauss-Schreiber (spherical TM) coordinates xi' + i eta' of a point."""
        d_lon = ((lon - self.lon0 + 180.0) % 360.0) - 180.0
        lam = math.radians(d_lon)
        clat = max(-89.999999, min(89.999999, lat))
        tau = math.tan(math.radians(clat))
        taup = self._tau_prime(tau)
        xip = math.atan2(taup, math.cos(lam))
        etap = math.asinh(math.sin(lam) / math.hypot(taup, math.cos(lam)))
        return complex(xip, etap), tau, taup, lam

    def forward(self, lat, lon):
        """Latitude, longitude (degrees) -> easting, northing (m)."""
        zp, _, _, _ = self._zeta_prime(lat, lon)
        zeta = zp + sum(a * cmath.sin(2 * j * zp) for j, a in enumerate(self.alpha, 1))
        return self.fe + self.k0_rect * zeta.imag, self.fn + self.k0_rect * zeta.real

    def inverse(self, easting, northing):
        """Easting, northing (m) -> latitude, longitude (degrees)."""
        zeta = complex((northing - self.fn) / self.k0_rect, (easting - self.fe) / self.k0_rect)
        zp = zeta - sum(b * cmath.sin(2 * j * zeta) for j, b in enumerate(self.beta, 1))
        xip, etap = zp.real, zp.imag
        taup = math.sin(xip) / math.hypot(math.sinh(etap), math.cos(xip))
        lam = math.atan2(math.sinh(etap), math.cos(xip))
        e2m = 1.0 - self.ell.e2
        tau = taup / e2m
        for _ in range(6):
            tp = self._tau_prime(tau)
            dtau = (taup - tp) * (1.0 + e2m * tau * tau) / (e2m * math.hypot(1.0, tau) * math.hypot(1.0, tp))
            tau += dtau
            if abs(dtau) < 1.5e-9 * max(1.0, abs(taup)):
                break
        lon = ((self.lon0 + math.degrees(lam) + 180.0) % 360.0) - 180.0
        return math.degrees(math.atan(tau)), lon

    def factors(self, lat, lon):
        """Grid convergence (degrees, bearing of grid north clockwise from true
        north) and point scale factor at a point."""
        zp, tau, taup, lam = self._zeta_prime(lat, lon)
        dzeta = 1.0 + sum(2 * j * a * cmath.cos(2 * j * zp) for j, a in enumerate(self.alpha, 1))
        p, q = dzeta.real, -dzeta.imag
        gamma = math.atan2(taup * math.sin(lam), math.cos(lam) * math.hypot(1.0, taup)) + math.atan2(q, p)
        sin_phi = math.sin(math.radians(lat))
        k = (self.k0_rect / self.ell.a * math.hypot(p, q) * math.hypot(1.0, tau)
             * math.sqrt(1.0 - self.ell.e2 * sin_phi * sin_phi) / math.hypot(taup, math.cos(lam)))
        return math.degrees(gamma), k


WGS84_ELLIPSOID = Ellipsoid("WGS 84", 6378137.0, 298.257223563)


class LocalFrame:
    """Conformal metric tangent frame centred on (lon0, lat0): true scale at centre,
    +X east, +Y north, safe across the antimeridian."""

    def __init__(self, lon0, lat0):
        self.lon0 = lon0
        self.lat0 = lat0
        self._tm = TransverseMercator(WGS84_ELLIPSOID, lon0, k0=1.0, false_easting=0.0, false_northing=0.0)
        self._x0, self._y0 = self._tm.forward(lat0, lon0)

    def fwd(self, lon, lat):
        x, y = self._tm.forward(lat, lon)
        return [x - self._x0, y - self._y0]

    def inv(self, x, y):
        lat, lon = self._tm.inverse(x + self._x0, y + self._y0)
        return [lon, lat]


def local_frame(lon0, lat0):
    """Return a LocalFrame centred on (lon0, lat0)."""
    return LocalFrame(lon0, lat0)
