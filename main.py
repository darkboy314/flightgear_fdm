from flightgear_python.fg_if import FDMConnection, HTTPConnection
import pygame
import numpy as np
import time
import pyproj
from pprint import pprint

def fdm_callback(fdm_data, event_pipe):
    if event_pipe.child_poll():
        lon, lat, alt, phi, theta, psi, = event_pipe.child_recv()  # unpack tuple
        # set only the data that we need to
        fdm_data['lon_rad'] = lon
        fdm_data['lat_rad'] = lat
        fdm_data['alt_m'] = alt
        fdm_data['phi_rad'] = phi
        fdm_data['theta_rad'] = theta
        fdm_data['psi_rad'] = psi
    return fdm_data  # return the whole structure

def a(F, m, rho, S, v, C_d): 
    F_total = F - np.sign(v) * 0.5 * rho * S * v ** 2 * C_d 
    return F_total / m

def alpha(tau, I):
    return tau / I

def body_vel_to_enu(vx_right, vy_forward, heading_rad): 
    """ 
    Map body-frame horizontal velocity (x=right, y=forward) to ENU (East, North). 
    heading_rad: heading/yaw from North, clockwise, in radians. 
    """ 
    VE = vy_forward * np.sin(heading_rad) + vx_right * np.cos(heading_rad) 
    VN = vy_forward * np.cos(heading_rad) - vx_right * np.sin(heading_rad) 
    return VE, VN

def update_utm(E0, N0, VE, VN, dt): 
    """ 
    Discrete position update in UTM using ENU velocities. 
    """ 
    return E0 + VE * dt, N0 + VN * dt

def get_control():
    pygame.joystick.init()
    joysticks = [pygame.joystick.Joystick(x) for x in range(pygame.joystick.get_count())]
    axis_joy = [[joysticks[0].get_axis(x) for x in range(6)], [joysticks[1].get_axis(x) for x in range(6)]]
    return axis_joy

def fdm(vel, F, t, pos, alt, phi, theta, psi, step):
    m = 1000
    rho = 1.293
    S = 1.0
    C_d = 0.2
    I = 1.0

    # UTM GCS conversion
    transformer_to_UTM = pyproj.Transformer.from_crs("EPSG:4326", "EPSG:3857", always_xy=True)
    transformer_to_GCS = pyproj.Transformer.from_crs("EPSG:3857", "EPSG:4326", always_xy=True)

    # linear move
    pos_UTM = transformer_to_UTM.transform(pos[0], pos[1])
    acc = a(F, m, rho, S, vel, C_d)
    vel += acc * step
    alt += vel[2] * step
    pos_UTM += vel[:2] * step
    pos_GCS = transformer_to_GCS.transform(pos_UTM[0], pos_UTM[1])

    # rotation
    acc_ang = alpha(t, I)
    phi = acc[1] * 0.2
    theta = acc[0] * -0.2
    psi += acc_ang * step

    # check
    if alt <= 0:
        alt = 0

    return vel, pos_GCS, alt, phi, theta, psi

"""
Start FlightGear with `--native-fdm=socket,out,30,localhost,5501,udp --native-fdm=socket,in,30,localhost,5502,udp`
(you probably also want `--fdm=null` and `--max-fps=30` to stop the simulation fighting with
these external commands)
"""
if __name__ == '__main__':  # NOTE: This is REQUIRED on Windows!
    fdm_conn = FDMConnection()
    fdm_event_pipe = fdm_conn.connect_rx('localhost', 5501, fdm_callback)
    fdm_conn.connect_tx('localhost', 5502)
    fdm_conn.start()  # Start the FDM RX/TX loop

    dt = 0.01
    alt = 4
    pos = np.array([-122.393339, 37.62874]) # lon lat in deg
    v = np.array([0.0, 0.0, 0.0]) # xyz speed (front left height)
    phi = 0.0
    theta = 0.0
    psi = 2.1816

    try:
        http_conn = HTTPConnection('localhost', 5050)
        pprint(http_conn.list_props('/', recurse_limit=0))

        lon_deg = http_conn.get_prop('/position/longitude-deg')
        lat_deg = http_conn.get_prop('/position/latitude-deg')
        alt_ft = http_conn.get_prop('/position/altitude-ft')

        print(lat_deg, lon_deg, alt_ft)
    except Exception as e:
        print(f"HTTP connection error: {e}")

    while True:
        axis = get_control()

        left_x = axis[0][0]
        left_y = axis[0][1]
        right_x = axis[1][0]
        right_y = axis[1][1]

        F = np.array([right_y * -1 * 1000, right_x * 1000, left_y * -1 * 1000000]) 
        t = left_x * 10
        v, pos, alt, phi, theta, psi = fdm(v, F, t, pos, alt, phi, theta, psi, dt)

        pos_rad = np.deg2rad(pos)

        pack = (pos_rad[0], pos_rad[1], alt, phi, theta, psi)      

        # could also do `fdm_conn.event_pipe.parent_send` so you just need to pass around `fdm_conn`
        fdm_event_pipe.parent_send(pack)  # send tuple

        try:
            lon_deg = http_conn.get_prop('/position/longitude-deg')
            lat_deg = http_conn.get_prop('/position/latitude-deg')
            alt_ft = http_conn.get_prop('/position/altitude-ft') 
        except NameError:
            pass

        time.sleep(dt)