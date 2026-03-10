class Const:
    # Earth radius, m
    R = 6_371_000

    # Gravitational Constant, m^3/kg/s^2
    G = 6.6743e-11

    # Earth mass, kg
    M = 5.972e24

    # Standard gravity at sea level in m/s^2
    g0 = 9.80665

    # Gravitational parameter, m^3/s^2
    MU = G * M

    # Sea level pressure, Pa
    P0 = 101325.0

    # Earth's angular velocity, rad/s
    OMEGA_EARTH = 7.292115e-5


def get_class(cls):
    parts = cls.split('.')
    module = ".".join(parts[:-1])
    m = __import__( module )
    for comp in parts[1:]:
        m = getattr(m, comp)
    return m