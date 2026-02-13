from flightgear_python.fg_if import FDMConnection, HTTPConnection
import pygame
import numpy as np
import time
import pyproj
from pprint import pprint


def fdm_callback(fdm_data, event_pipe):
    if event_pipe.child_poll():
        (
            lon,
            lat,
            alt,
            phi,
            theta,
            psi,
        ) = event_pipe.child_recv()  # unpack tuple
        # set only the data that we need to
        fdm_data["lon_rad"] = lon
        fdm_data["lat_rad"] = lat
        fdm_data["alt_m"] = alt
        fdm_data["phi_rad"] = phi
        fdm_data["theta_rad"] = theta
        fdm_data["psi_rad"] = psi
    return fdm_data  # return the whole structure


def f_air(v, rho, S, C_d):
    return np.sign(v) * 0.5 * rho * S * v**2 * C_d


def G(m, g):
    return m * g


def alpha(tau, I):
    return tau / I


def body_to_enu(psi_rad):
    mat = np.array(
        [
            [np.cos(psi_rad), np.sin(psi_rad), 0],
            [-np.sin(psi_rad), np.cos(psi_rad), 0],
            [0, 0, 1],
        ]
    )
    return mat


def get_axis(joys):
    pygame.event.get()
    axis_joy = [[joy.get_axis(x) for x in range(6)] for joy in joys]
    return axis_joy


def fdm(vel, F, t, pos, alt, phi, theta, psi, dt):
    # Transformations
    mat = body_to_enu(psi)

    # Move
    pos_UTM = transformer_to_UTM.transform(pos[0], pos[1])

    vel_local = mat.T @ vel
    drag = f_air(vel_local, rho, S, C_d)

    acc_local = (F - drag) / m
    acc = mat @ acc_local

    vel += acc * dt
    alt += vel[2] * dt
    pos_UTM += vel[:2] * dt

    pos = transformer_to_GCS.transform(pos_UTM[0], pos_UTM[1])

    # Rotation
    acc_ang = alpha(t, I)
    psi += acc_ang * dt

    phi = np.arctan2(acc_local[0] / 6, 9.8)
    theta = np.arctan2(-acc_local[1] / 6, 9.8)

    return vel, pos, alt, phi, theta, psi


""" 
Start FlightGear with `--native-fdm=socket,out,30,localhost,5501,udp --native-fdm=socket,in,30,localhost,5502,udp`
(you probably also want `--fdm=null` and `--max-fps=30` to stop the simulation fighting with
these external commands)
"""
if __name__ == "__main__":  # NOTE: This is REQUIRED on Windows!
    fdm_conn = FDMConnection()
    fdm_event_pipe = fdm_conn.connect_rx("localhost", 5501, fdm_callback)
    fdm_conn.connect_tx("localhost", 5502)
    fdm_conn.start()  # Start the FDM RX/TX loop

    # init position
    dt = 1 / 60
    alt = 4.2  # altitude in m
    pos = np.array([-122.393339, 37.62874])  # lon lat in deg
    v = np.array([0.0, 0.0, 0.0])  # xyz speed in global
    phi = 0.0  # roll in rad
    theta = 0.0  # pitch in rad
    psi = 2.04  # yaw in rad

    # physical properties
    m = 1
    rho = 1.293
    C_d = 0.6
    S = 2.0
    I = 10.0

    # init joysticks
    pygame.init()
    pygame.joystick.init()
    num_joys = pygame.joystick.get_count()
    joys = [pygame.joystick.Joystick(x) for x in range(num_joys)]
    for joy in joys:
        joy.init()

    # UTM GCS conversion transformer
    transformer_to_UTM = pyproj.Transformer.from_crs(
        "EPSG:4326", "EPSG:3857", always_xy=True
    )
    transformer_to_GCS = pyproj.Transformer.from_crs(
        "EPSG:3857", "EPSG:4326", always_xy=True
    )

    try:
        http_conn = HTTPConnection("localhost", 5050)
        pprint(http_conn.list_props("/", recurse_limit=0))

        lon_deg = http_conn.get_prop("/position/longitude-deg")
        lat_deg = http_conn.get_prop("/position/latitude-deg")
        alt_ft = http_conn.get_prop("/position/altitude-ft")

        print(lat_deg, lon_deg, alt_ft)
    except Exception as e:
        print(f"HTTP connection error: {e}")

    try:
        while True:
            axis = get_axis(joys)

            left_x = axis[0][0]
            left_y = axis[0][1]
            right_x = axis[1][0]
            right_y = axis[1][1]

            F = np.array([right_x * 10, right_y * -1 * 10, left_y * -1 * 10])
            t = left_x * 10
            v, pos, alt, phi, theta, psi = fdm(v, F, t, pos, alt, phi, theta, psi, dt)

            pos_rad = np.deg2rad(pos)

            pack = (pos_rad[0], pos_rad[1], alt, phi, theta, psi)

            # could also do `fdm_conn.event_pipe.parent_send` so you just need to pass around `fdm_conn`
            fdm_event_pipe.parent_send(pack)  # send tuple

            time.sleep(dt)

    except KeyboardInterrupt:
        fdm_conn.stop()
