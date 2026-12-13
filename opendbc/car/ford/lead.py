from collections import deque
from typing import NamedTuple

import numpy as np

from opendbc.car import DT_CTRL

# TRON alpha longitudinal: ACCDATA is signed, so openpilot drives the truck with a made-up lead that the panda adds to the
# radar's frames, placed where the following term below asks for openpilot's command at the driver's gap setting. Its
# range follows its range rate.

# the set-speed term, by speed over the set speed
SET_SPEED_ERROR_BP = [-4.0, -0.5, 0.0, 0.3, 1.5, 6.5]  # m/s
SET_SPEED_ACCEL_V = [3.0, 1.0, 0.0, -0.05, -1.0, -2.0]  # m/s^2
# when speed is above the set speed (engage or exit from gas override), the camera ramps its internal target speed
# down toward the set speed at this rate before feeding the set-speed table
SET_SPEED_RAMP_DECEL = 0.1562  # m/s^2

# the following term this code models: the request for a lead at a range, closing at a speed, by the truck's speed, at
# a gap setting (each gap has its own table and following gap)
FOLLOW_CLOSING_BP = [-5.0, -2.5, 0.0, 2.0, 5.0, 10.0, 14.5]  # m/s, positive when closing
FOLLOW_RANGE_BP = [5.0, 10.0, 15.0, 20.0, 30.0, 40.0, 60.0, 80.0, 100.0, 120.0]  # m
SPEED_BP = [5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0]  # m/s
FOLLOW_SPEED_BP = {1: SPEED_BP, 2: SPEED_BP, 3: [10.0, 20.0, 30.0], 4: SPEED_BP}  # gap 3's table has its own breakpoints
FOLLOW_ACCEL = {  # m/s^2, by gap setting: [truck speed][closing speed][range]
  1: [
    [[1.24, 1.46, 1.56, 1.62, 1.74, 1.77, 1.76, 1.76, 1.75, 1.75],
     [0.61, 0.83, 0.98, 1.08, 1.28, 1.34, 1.32, 1.30, 1.27, 1.25],
     [-0.50, -0.25, 0.27, 0.37, 0.53, 0.59, 0.56, 0.51, 0.52, 0.52],
     [-2.06, -0.97, -0.53, 0.02, 0.18, 0.20, 0.43, 0.48, 0.48, 0.48],
     [-3.79, -2.19, -1.44, -0.98, -0.22, 0.09, 0.43, 0.48, 0.48, 0.48],
     [-4.82, -2.19, -1.44, -1.14, -0.22, 0.09, 0.43, 0.48, 0.48, 0.48],
     [-4.82, -2.19, -1.44, -1.14, -0.22, 0.09, 0.43, 0.48, 0.48, 0.48]],
    [[1.19, 1.22, 1.35, 1.52, 1.66, 1.75, 1.77, 1.76, 1.76, 1.76],
     [0.45, 0.51, 0.72, 0.91, 1.13, 1.30, 1.33, 1.31, 1.28, 1.25],
     [-0.70, -0.55, -0.38, 0.00, 0.41, 0.55, 0.57, 0.52, 0.51, 0.52],
     [-2.50, -2.09, -1.23, -0.72, 0.13, 0.19, 0.20, 0.22, 0.25, 0.24],
     [-3.86, -3.81, -2.60, -1.65, -0.92, -0.53, -0.16, 0.04, 0.10, 0.11],
     [-5.51, -5.51, -4.65, -3.52, -2.41, -1.93, -1.32, -0.73, -0.40, 0.11],
     [-6.45, -6.61, -4.65, -3.52, -2.41, -1.93, -1.43, -0.91, -0.40, 0.11]],
    [[1.18, 1.19, 1.25, 1.38, 1.61, 1.72, 1.82, 1.83, 1.83, 1.83],
     [0.45, 0.45, 0.53, 0.73, 1.03, 1.23, 1.37, 1.36, 1.33, 1.31],
     [-0.70, -0.69, -0.42, -0.37, 0.31, 0.48, 0.58, 0.54, 0.52, 0.52],
     [-2.52, -2.48, -1.75, -1.12, -0.35, 0.16, 0.20, 0.21, 0.24, 0.25],
     [-3.88, -3.85, -3.29, -2.31, -1.18, -0.72, -0.24, -0.00, 0.10, 0.10],
     [-5.39, -5.44, -5.45, -4.95, -3.36, -2.43, -1.43, -0.75, -0.53, -0.37],
     [-6.45, -6.51, -6.64, -6.60, -4.94, -3.86, -2.70, -2.04, -1.50, -1.10]],
    [[1.19, 1.18, 1.20, 1.34, 1.58, 1.71, 1.86, 1.91, 1.93, 1.93],
     [0.45, 0.45, 0.49, 0.70, 1.02, 1.21, 1.42, 1.45, 1.45, 1.43],
     [-0.70, -0.65, -0.41, -0.37, 0.25, 0.47, 0.64, 0.66, 0.66, 0.65],
     [-2.52, -2.33, -1.68, -1.12, -0.52, 0.13, 0.23, 0.23, 0.26, 0.27],
     [-3.86, -3.79, -3.18, -2.28, -1.22, -0.79, -0.24, 0.00, 0.10, 0.10],
     [-5.36, -5.43, -5.45, -4.74, -3.23, -2.39, -1.41, -0.76, -0.54, -0.38],
     [-6.41, -6.49, -6.60, -6.58, -5.73, -4.48, -2.80, -1.71, -1.34, -1.05]],
    [[1.13, 1.14, 1.18, 1.30, 1.54, 1.66, 1.85, 1.90, 1.93, 1.93],
     [0.41, 0.42, 0.44, 0.62, 0.96, 1.14, 1.41, 1.49, 1.51, 1.49],
     [-0.70, -0.63, -0.41, -0.38, 0.10, 0.41, 0.65, 0.77, 0.83, 0.85],
     [-2.53, -2.27, -1.69, -1.21, -0.59, 0.01, 0.25, 0.28, 0.33, 0.32],
     [-3.92, -3.79, -3.21, -2.43, -1.37, -0.90, -0.24, 0.06, 0.10, 0.10],
     [-5.40, -5.46, -5.49, -4.93, -3.33, -2.45, -1.46, -0.85, -0.54, -0.33],
     [-6.46, -6.50, -6.53, -6.57, -5.66, -4.37, -2.86, -1.74, -1.36, -1.06]],
    [[1.07, 1.08, 1.11, 1.17, 1.47, 1.62, 1.84, 1.90, 1.93, 1.93],
     [0.34, 0.34, 0.38, 0.49, 0.86, 1.06, 1.38, 1.48, 1.52, 1.49],
     [-0.70, -0.66, -0.47, -0.34, -0.06, 0.34, 0.60, 0.74, 0.83, 0.85],
     [-2.52, -2.36, -1.82, -1.37, -0.68, -0.35, 0.23, 0.30, 0.36, 0.35],
     [-3.91, -3.84, -3.44, -2.64, -1.60, -1.02, -0.42, 0.02, 0.10, 0.12],
     [-5.46, -5.50, -5.50, -5.26, -3.61, -2.68, -1.53, -0.96, -0.49, -0.19],
     [-6.52, -6.53, -6.55, -6.56, -5.87, -4.54, -3.03, -1.89, -1.46, -1.15]],
    [[1.02, 1.03, 1.05, 1.07, 1.38, 1.58, 1.80, 1.89, 1.93, 1.93],
     [0.27, 0.27, 0.29, 0.34, 0.73, 1.00, 1.33, 1.46, 1.52, 1.50],
     [-0.70, -0.69, -0.52, -0.39, -0.20, 0.18, 0.57, 0.72, 0.83, 0.85],
     [-2.51, -2.43, -1.94, -1.52, -0.88, -0.46, 0.20, 0.29, 0.36, 0.37],
     [-3.91, -3.88, -3.51, -2.92, -1.84, -1.16, -0.62, -0.05, 0.10, 0.11],
     [-5.47, -5.49, -5.53, -5.30, -3.91, -2.86, -1.67, -1.09, -0.61, -0.24],
     [-6.36, -6.59, -6.58, -6.55, -6.20, -4.88, -3.21, -2.02, -1.54, -1.22]],
  ],
  2: [
    [[1.21, 1.36, 1.53, 1.62, 1.75, 1.79, 1.78, 1.78, 1.77, 1.78],
     [0.56, 0.78, 0.97, 1.08, 1.28, 1.35, 1.33, 1.31, 1.28, 1.26],
     [-0.50, -0.25, 0.27, 0.37, 0.53, 0.59, 0.56, 0.51, 0.52, 0.52],
     [-2.01, -0.95, -0.55, 0.00, 0.18, 0.20, 0.43, 0.48, 0.48, 0.48],
     [-3.79, -2.19, -1.44, -1.00, -0.22, 0.09, 0.43, 0.48, 0.48, 0.48],
     [-4.82, -2.19, -1.44, -1.14, -0.22, 0.09, 0.43, 0.48, 0.48, 0.48],
     [-4.82, -2.19, -1.44, -1.14, -0.22, 0.09, 0.43, 0.48, 0.48, 0.48]],
    [[1.18, 1.18, 1.20, 1.33, 1.60, 1.73, 1.86, 1.90, 1.91, 1.91],
     [0.45, 0.45, 0.50, 0.72, 1.05, 1.26, 1.40, 1.41, 1.40, 1.37],
     [-0.70, -0.66, -0.41, -0.27, 0.35, 0.51, 0.61, 0.55, 0.53, 0.54],
     [-2.49, -2.32, -1.54, -0.92, -0.11, 0.18, 0.21, 0.22, 0.25, 0.26],
     [-3.85, -3.86, -2.97, -1.87, -1.04, -0.61, -0.20, 0.02, 0.10, 0.11],
     [-5.51, -5.51, -4.65, -3.52, -2.41, -1.93, -1.40, -0.76, -0.40, 0.11],
     [-6.45, -6.55, -4.65, -3.52, -2.41, -1.93, -1.43, -0.91, -0.40, 0.11]],
    [[1.15, 1.14, 1.16, 1.26, 1.53, 1.66, 1.85, 1.90, 1.93, 1.92],
     [0.42, 0.42, 0.43, 0.61, 0.97, 1.16, 1.41, 1.48, 1.50, 1.48],
     [-0.69, -0.61, -0.41, -0.37, 0.16, 0.45, 0.65, 0.76, 0.81, 0.83],
     [-2.51, -2.17, -1.58, -1.09, -0.52, 0.12, 0.24, 0.27, 0.30, 0.30],
     [-3.88, -3.71, -2.90, -2.08, -1.13, -0.74, -0.25, -0.01, 0.10, 0.10],
     [-5.46, -5.49, -5.27, -4.50, -3.09, -2.28, -1.33, -0.72, -0.52, -0.37],
     [-6.47, -6.65, -6.61, -6.52, -4.94, -3.86, -2.70, -1.93, -1.43, -1.08]],
    [[1.08, 1.08, 1.10, 1.16, 1.46, 1.62, 1.84, 1.90, 1.93, 1.93],
     [0.34, 0.35, 0.36, 0.50, 0.87, 1.08, 1.40, 1.48, 1.52, 1.49],
     [-0.69, -0.62, -0.43, -0.39, -0.01, 0.39, 0.64, 0.76, 0.83, 0.85],
     [-2.51, -2.21, -1.67, -1.24, -0.61, -0.04, 0.27, 0.31, 0.35, 0.34],
     [-3.87, -3.68, -3.05, -2.26, -1.27, -0.88, -0.30, -0.02, 0.08, 0.12],
     [-5.38, -5.44, -5.41, -4.54, -3.12, -2.31, -1.35, -0.77, -0.55, -0.39],
     [-6.48, -6.53, -6.62, -6.49, -5.43, -4.28, -2.66, -1.64, -1.30, -1.02]],
    [[0.97, 0.99, 1.02, 1.06, 1.34, 1.54, 1.77, 1.88, 1.93, 1.93],
     [0.25, 0.25, 0.28, 0.34, 0.72, 0.99, 1.33, 1.47, 1.53, 1.50],
     [-0.69, -0.65, -0.49, -0.40, -0.21, 0.21, 0.60, 0.73, 0.83, 0.85],
     [-2.51, -2.31, -1.83, -1.43, -0.79, -0.46, 0.24, 0.30, 0.37, 0.37],
     [-3.92, -3.78, -3.35, -2.62, -1.61, -1.02, -0.42, -0.02, 0.08, 0.12],
     [-5.39, -5.45, -5.36, -4.85, -3.36, -2.55, -1.50, -0.93, -0.60, -0.39],
     [-6.48, -6.50, -6.52, -6.55, -5.51, -4.23, -2.89, -1.84, -1.41, -1.08]],
    [[0.91, 0.93, 0.95, 0.98, 1.16, 1.40, 1.69, 1.86, 1.92, 1.93],
     [0.17, 0.17, 0.19, 0.22, 0.49, 0.80, 1.20, 1.43, 1.52, 1.51],
     [-0.70, -0.69, -0.57, -0.44, -0.29, -0.05, 0.47, 0.67, 0.83, 0.85],
     [-2.52, -2.49, -2.05, -1.65, -1.08, -0.60, 0.08, 0.27, 0.37, 0.39],
     [-3.93, -3.88, -3.50, -3.01, -2.00, -1.29, -0.77, -0.12, 0.09, 0.10],
     [-5.50, -5.49, -5.52, -5.32, -4.01, -2.96, -1.74, -1.11, -0.69, -0.38],
     [-6.32, -6.56, -6.54, -6.49, -5.85, -4.69, -3.15, -2.05, -1.55, -1.22]],
    [[0.91, 0.91, 0.92, 0.94, 1.04, 1.26, 1.62, 1.84, 1.91, 1.93],
     [0.14, 0.14, 0.15, 0.17, 0.32, 0.61, 1.08, 1.39, 1.50, 1.52],
     [-0.70, -0.69, -0.62, -0.51, -0.36, -0.21, 0.37, 0.63, 0.80, 0.85],
     [-2.52, -2.49, -2.21, -1.84, -1.28, -0.83, -0.23, 0.24, 0.36, 0.40],
     [-3.88, -3.87, -3.61, -3.18, -2.26, -1.49, -0.82, -0.34, 0.07, 0.09],
     [-5.53, -5.51, -5.50, -5.43, -4.38, -3.27, -1.96, -1.27, -0.86, -0.44],
     [-6.02, -6.49, -6.61, -6.54, -6.07, -5.15, -3.39, -2.34, -1.67, -1.33]],
  ],
  3: [
    [[1.14, 1.14, 1.15, 1.23, 1.53, 1.68, 1.86, 1.91, 1.93, 1.93],
     [0.41, 0.42, 0.44, 0.70, 1.04, 1.24, 1.43, 1.47, 1.47, 1.44],
     [-0.70, -0.63, -0.40, -0.35, 0.29, 0.49, 0.68, 0.69, 0.69, 0.68],
     [-2.48, -2.18, -1.52, -0.97, -0.30, 0.16, 0.24, 0.23, 0.28, 0.28],
     [-3.86, -3.78, -2.78, -1.84, -1.06, -0.65, -0.21, 0.02, 0.10, 0.11],
     [-5.52, -5.52, -4.65, -3.52, -2.41, -1.93, -1.32, -0.74, -0.40, 0.11],
     [-6.45, -6.64, -4.65, -3.52, -2.41, -1.93, -1.43, -0.91, -0.40, 0.11]],
    [[0.93, 0.94, 0.97, 1.01, 1.24, 1.46, 1.73, 1.86, 1.93, 1.93],
     [0.20, 0.20, 0.23, 0.26, 0.62, 0.92, 1.27, 1.45, 1.53, 1.50],
     [-0.69, -0.67, -0.52, -0.41, -0.29, 0.11, 0.56, 0.72, 0.83, 0.85],
     [-2.52, -2.37, -1.89, -1.49, -0.85, -0.50, 0.24, 0.30, 0.37, 0.37],
     [-3.89, -3.75, -3.32, -2.61, -1.60, -1.02, -0.47, -0.09, 0.05, 0.12],
     [-5.41, -5.48, -5.41, -4.81, -3.30, -2.48, -1.45, -0.86, -0.60, -0.42],
     [-6.51, -6.54, -6.57, -6.48, -5.48, -4.28, -2.75, -1.70, -1.34, -1.06]],
    [[0.90, 0.91, 0.91, 0.94, 0.99, 1.18, 1.52, 1.72, 1.86, 1.93],
     [0.14, 0.14, 0.14, 0.18, 0.28, 0.51, 0.96, 1.23, 1.44, 1.52],
     [-0.70, -0.69, -0.65, -0.54, -0.33, -0.16, 0.20, 0.53, 0.74, 0.84],
     [-2.48, -2.45, -2.29, -1.97, -1.39, -0.93, -0.37, 0.14, 0.34, 0.40],
     [-3.88, -3.82, -3.65, -3.29, -2.40, -1.61, -0.82, -0.48, -0.07, 0.05],
     [-5.49, -5.47, -5.47, -5.41, -4.33, -3.24, -1.96, -1.26, -0.87, -0.56],
     [-5.99, -6.46, -6.55, -6.44, -5.94, -4.98, -3.32, -2.25, -1.59, -1.27]],
  ],
  4: [
    [[1.17, 1.25, 1.51, 1.62, 1.76, 1.85, 1.90, 1.95, 1.95, 1.96],
     [0.48, 0.72, 0.97, 1.10, 1.26, 1.37, 1.40, 1.42, 1.40, 1.39],
     [-0.50, -0.20, 0.28, 0.38, 0.52, 0.58, 0.56, 0.52, 0.52, 0.52],
     [-1.94, -0.91, -0.49, -0.05, 0.17, 0.20, 0.43, 0.48, 0.48, 0.48],
     [-3.79, -2.19, -1.44, -1.02, -0.22, 0.09, 0.43, 0.48, 0.48, 0.48],
     [-4.82, -2.19, -1.44, -1.14, -0.22, 0.09, 0.43, 0.48, 0.48, 0.48],
     [-4.82, -2.19, -1.44, -1.14, -0.22, 0.09, 0.43, 0.48, 0.48, 0.48]],
    [[1.04, 1.06, 1.08, 1.21, 1.51, 1.68, 1.86, 1.91, 1.94, 1.94],
     [0.34, 0.35, 0.39, 0.64, 1.00, 1.21, 1.43, 1.50, 1.52, 1.50],
     [-0.69, -0.51, -0.39, -0.25, 0.34, 0.49, 0.68, 0.80, 0.84, 0.86],
     [-2.45, -1.82, -1.22, -0.76, -0.18, 0.18, 0.25, 0.29, 0.32, 0.31],
     [-3.80, -3.18, -2.19, -1.46, -0.95, -0.62, -0.19, 0.03, 0.10, 0.11],
     [-5.51, -5.52, -4.65, -3.52, -2.41, -1.93, -1.18, -0.71, -0.40, 0.11],
     [-6.53, -6.63, -4.65, -3.52, -2.41, -1.93, -1.43, -0.91, -0.40, 0.11]],
    [[0.92, 0.94, 0.96, 0.98, 1.16, 1.40, 1.71, 1.87, 1.92, 1.93],
     [0.20, 0.20, 0.21, 0.23, 0.54, 0.87, 1.27, 1.45, 1.53, 1.51],
     [-0.69, -0.67, -0.52, -0.41, -0.30, 0.10, 0.57, 0.72, 0.83, 0.85],
     [-2.54, -2.37, -1.88, -1.47, -0.83, -0.40, 0.25, 0.31, 0.37, 0.37],
     [-3.91, -3.72, -3.20, -2.43, -1.44, -0.95, -0.40, -0.07, 0.06, 0.12],
     [-5.49, -5.50, -5.37, -4.44, -3.07, -2.29, -1.35, -0.76, -0.56, -0.41],
     [-6.51, -6.63, -6.57, -6.39, -4.94, -3.86, -2.70, -1.90, -1.39, -1.05]],
    [[0.90, 0.90, 0.90, 0.92, 0.99, 1.19, 1.60, 1.82, 1.90, 1.93],
     [0.14, 0.14, 0.14, 0.16, 0.29, 0.56, 1.08, 1.40, 1.50, 1.52],
     [-0.70, -0.69, -0.61, -0.50, -0.39, -0.23, 0.41, 0.66, 0.81, 0.86],
     [-2.52, -2.49, -2.14, -1.77, -1.20, -0.72, 0.07, 0.28, 0.36, 0.39],
     [-3.90, -3.86, -3.44, -2.96, -1.99, -1.25, -0.69, -0.23, -0.00, 0.09],
     [-5.43, -5.46, -5.46, -5.11, -3.66, -2.73, -1.59, -0.95, -0.65, -0.47],
     [-6.56, -6.56, -6.53, -6.56, -5.70, -4.35, -2.92, -1.82, -1.41, -1.09]],
    [[0.90, 0.90, 0.90, 0.91, 0.93, 1.02, 1.38, 1.68, 1.88, 1.94],
     [0.14, 0.14, 0.14, 0.15, 0.17, 0.33, 0.87, 1.24, 1.46, 1.53],
     [-0.70, -0.69, -0.68, -0.58, -0.41, -0.39, 0.07, 0.54, 0.75, 0.86],
     [-2.51, -2.48, -2.36, -2.04, -1.50, -1.06, -0.33, 0.22, 0.33, 0.40],
     [-3.89, -3.86, -3.64, -3.28, -2.49, -1.71, -0.81, -0.49, -0.09, 0.04],
     [-5.46, -5.45, -5.45, -5.37, -4.28, -3.19, -1.94, -1.21, -0.82, -0.57],
     [-6.13, -6.58, -6.55, -6.50, -5.98, -4.86, -3.24, -2.17, -1.57, -1.23]],
    [[0.90, 0.90, 0.90, 0.90, 0.91, 0.92, 1.11, 1.56, 1.78, 1.91],
     [0.14, 0.14, 0.14, 0.14, 0.16, 0.21, 0.51, 1.03, 1.36, 1.52],
     [-0.70, -0.69, -0.69, -0.65, -0.48, -0.40, -0.20, 0.28, 0.63, 0.86],
     [-2.48, -2.48, -2.44, -2.22, -1.76, -1.35, -0.68, -0.05, 0.26, 0.39],
     [-3.89, -3.85, -3.69, -3.45, -2.96, -2.22, -1.03, -0.73, -0.30, -0.03],
     [-5.16, -5.49, -5.43, -5.29, -4.74, -3.77, -2.43, -1.48, -1.02, -0.73],
     [-5.57, -6.02, -6.43, -6.59, -6.10, -5.28, -3.64, -2.54, -1.69, -1.37]],
    [[0.90, 0.90, 0.90, 0.90, 0.90, 0.91, 1.00, 1.32, 1.65, 1.87],
     [0.14, 0.14, 0.14, 0.14, 0.15, 0.17, 0.28, 0.79, 1.17, 1.45],
     [-0.70, -0.69, -0.69, -0.69, -0.55, -0.41, -0.39, 0.00, 0.46, 0.77],
     [-2.49, -2.49, -2.50, -2.43, -1.95, -1.56, -0.93, -0.39, 0.16, 0.32],
     [-3.87, -3.89, -3.87, -3.69, -3.15, -2.53, -1.47, -0.86, -0.64, -0.13],
     [-4.82, -5.20, -5.53, -5.41, -4.98, -4.17, -2.76, -1.81, -1.19, -0.92],
     [-5.12, -5.54, -5.92, -6.28, -6.43, -5.75, -4.04, -2.88, -1.94, -1.45]],
  ],
}
FOLLOW_TABLE = {gap: np.array(table).transpose(0, 2, 1) for gap, table in FOLLOW_ACCEL.items()}  # [truck speed][range][closing speed]
# the following gap, where a new lead is placed: GAP + T x the lead's speed, T by the truck's speed and gap setting
GAP = 6.0  # m
TIME_GAP_BP = [0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 45.0, 55.0]  # m/s
TIME_GAP = {  # s, by gap setting
  1: [0.5, 1.2, 1.0, 0.9, 0.8, 0.8, 0.8, 0.81, 0.82, 0.84],
  2: [0.5, 1.2, 1.24, 1.28, 1.16, 1.16, 1.2, 1.21, 1.22, 1.24],
  3: [0.5, 1.2, 1.4, 1.6, 1.56, 1.56, 1.6, 1.61, 1.62, 1.64],
  4: [0.5, 1.2, 1.75, 2.1, 2.06, 2.06, 2.1, 2.11, 2.12, 2.14],
}

# how fast the lead's range rate may change (closing fast for braking; opening gentler so the camera tracker keeps lock)
RANGE_RATE_STEP = 0.05  # m/s per frame
RANGE_RATE_OPEN_STEP = 0.025  # m/s per frame
BIRTH_HOLD = 0.4  # s, a new lead keeps its birth range rate this long
MAX_LEAD_DECEL = 6.0  # m/s^2, the lead's ground speed falls no faster than this
# a lead needs ground speed >= BIRTH_SPEED (above camera's 7.5 m/s protection gate) at birth: engaged that requires
# v_ego >= BIRTH_SPEED; disengaged (ACC off) an opening birth works down to DISENGAGED_BIRTH_SPEED
BIRTH_SPEED = 8.0  # m/s
DISENGAGED_BIRTH_SPEED = 3.5  # m/s
PARK_MARGIN = 0.2  # m/s^2
PARK_HOLD_MARGIN = 4.0  # m, margin beyond gap_range so a parked lead still holds for low-speed engage
PARK_HOLD_MAX_OPENING = 0.5  # m/s, wait for a disengaged low-speed birth to settle before engaging below BIRTH_SPEED
# disengaged, a lead closing faster than this is dropped rather than parked
PARK_MAX_CLOSING = 1.0  # m/s
# Below LOW_SPEED the lead moves as openpilot asks the truck to, and stops when it stops. Pulling away, it gets ahead
# of the truck by at most PULL_AWAY_SPEED at PULL_AWAY_ACCEL, less as openpilot asks less
LOW_SPEED = 9.9  # m/s
PULL_AWAY_SPEED = 2.0  # m/s
PULL_AWAY_ACCEL = 1.5  # m/s^2
# the lead stops closing before the 2 m clip and opening before the 120 m clip, where its range would no longer follow
# its range rate
STOP_RANGE, FAR_RANGE = 3.0, 100.0  # m
STOP_TIME = 1.0  # s

# the Ford safety mode's bounds
MIN_RANGE, MAX_RANGE = 2.0, 120.0  # m
MIN_RANGE_RATE, MAX_RANGE_RATE = -14.5, 5.0  # m/s
MAX_AZIMUTH = 0.32  # rad, short of the safety mode's +/-0.35 rad clamp, where the camera drops the lead
AZIMUTH_MIN_SPEED = 1.5  # m/s, tracks the camera's 1.0 m/s path-curvature cutoff down through tight low-speed turns
# the lead's azimuth moves at most this fast, so a sudden swing of the yaw rate (a swerve) doesn't jump it sideways
MAX_AZIMUTH_RATE = 0.25  # rad/s
# in a tight bend the lead comes in onto the arc at most this much faster than its range rate, so it doesn't jump
ARC_RANGE_RATE = 4.0  # m/s

# Delay-matched disturbance observer (DOB): absorbs cross-vehicle calibration offsets (missing distance margin,
# low-speed time-gap differences, unavailable GTW) and closed-loop braking lead-decel feedforward by comparing the
# camera's 0x186 acceleration against the pipeline-delayed nominal following model of the emitted lead
DOB_DELAY_FRAMES = round(0.35 / DT_CTRL)
DOB_LAG_TAU = 0.15  # s
DOB_TAU = 1.5  # s
DOB_UNWIND_TAU = 0.30  # s, fast unwind of negative braking bias when accelerating again
DOB_MAX = 0.9  # m/s^2
DOB_MIN_FORD_ACCEL = -3.3  # m/s^2, freeze near camera brake floor clamp
DOB_MAX_FORD_ACCEL = 2.2  # m/s^2, freeze near camera upper accel ceiling

# Lost lead: once armed, cruise's request held above openpilot's pipeline-delayed command for LOST_LEAD_FRAMES cancels
# cruise, and cruise asking for more than LOST_LEAD_FAST_ACCEL (below LOST_LEAD_COAST_SPEED, LOST_LEAD_LOW_SPEED_ACCEL)
# while openpilot asks to slow for LOST_LEAD_FAST_FRAMES. A spell back of up to LOST_LEAD_BRIDGE_FRAMES doesn't reset
LOST_LEAD_DELAY_FRAMES = DOB_DELAY_FRAMES
LOST_LEAD_MARGIN = 0.3  # m/s^2
LOST_LEAD_FRAMES = round(1.0 / DT_CTRL)
LOST_LEAD_FAST_ACCEL = 0.5  # m/s^2
LOST_LEAD_FAST_FRAMES = round(0.5 / DT_CTRL)
LOST_LEAD_ARMING_FRAMES = round(2.5 / DT_CTRL)  # a new lead is held this long before it can count as lost
LOST_LEAD_BRIDGE_FRAMES = round(0.25 / DT_CTRL)
# a request below this doesn't count toward a lost lead
LOST_LEAD_FORD_MIN = -1.3  # m/s^2
# Below LOW_SPEED the request counts toward a lost lead only above LOST_LEAD_LOW_SPEED_ACCEL, or, from
# LOST_LEAD_COAST_SPEED, above LOST_LEAD_LOW_SPEED_COAST while openpilot asks for less than LOST_LEAD_LOW_SPEED_SLOW
LOST_LEAD_COAST_SPEED = 2.0  # m/s
LOST_LEAD_LOW_SPEED_ACCEL = 0.9  # m/s^2
LOST_LEAD_LOW_SPEED_COAST = -0.1  # m/s^2
LOST_LEAD_LOW_SPEED_SLOW = -0.5  # m/s^2


class Lead(NamedTuple):
  range: float
  range_rate: float
  age: float = BIRTH_HOLD  # s since it was born
  v_ground: float = 0.0  # m/s, its speed over the ground when sent


def set_speed_accel(v_ego: float, v_cruise: float) -> float:
  return float(np.interp(v_ego - v_cruise, SET_SPEED_ERROR_BP, SET_SPEED_ACCEL_V))


def ramp_set_speed(v_ramp: float | None, v_ego: float, v_cruise: float, engaged: bool, override: bool = False) -> float:
  # tracks the camera's internal downward speed ramp when v_ego > v_cruise; callers take max(v_cruise, v_ramp)
  if not engaged or override or v_ramp is None or v_ego <= v_cruise:
    return v_ego
  return max(v_cruise, v_ramp - SET_SPEED_RAMP_DECEL * DT_CTRL)


def interp_rows(x: float, bp: list[float], rows: np.ndarray) -> np.ndarray:
  # np.interp along the first axis
  x = float(np.clip(x, bp[0], bp[-1]))
  i = min(int(np.searchsorted(bp, x, side='right')) - 1, len(bp) - 2)
  w = (x - bp[i]) / (bp[i + 1] - bp[i])
  return (1.0 - w) * rows[i] + w * rows[i + 1]


def closing_speed(accel: float, v_ego: float, rng: float, follow: np.ndarray) -> float:
  # the closing speed at which the following term asks for accel, which falls as the lead closes faster
  by_closing = interp_rows(rng, FOLLOW_RANGE_BP, follow)
  wanted = float(np.interp(accel, by_closing[::-1], FOLLOW_CLOSING_BP[::-1]))
  return max(min(wanted, v_ego, max(0.0, (rng - STOP_RANGE) / STOP_TIME)), -max(0.0, (FAR_RANGE - rng) / STOP_TIME))


def follow_accel(rng: float, closing: float, follow: np.ndarray) -> float:
  # forward lookup of the following table for a lead at rng closing at closing (inverse of closing_speed)
  by_closing = interp_rows(rng, FOLLOW_RANGE_BP, follow)
  return float(np.interp(closing, FOLLOW_CLOSING_BP, by_closing))


def following(v_ego: float, gap: int) -> np.ndarray:
  # the following term's table at the truck's speed and gap setting: [range][closing speed]
  return interp_rows(v_ego, FOLLOW_SPEED_BP[gap], FOLLOW_TABLE[gap])


def gap_range(v_lead: float, v_ego: float, gap: int) -> float:
  # the following gap to a lead at v_lead
  return GAP + float(np.interp(v_ego, TIME_GAP_BP, TIME_GAP[gap])) * v_lead


def lead_holds(lead: Lead | None, v_ego: float, gap: int) -> bool:
  # a kept lead that has finished its birth hold, is not pulling away fast, and sits near its following gap
  return (lead is not None and gap in TIME_GAP and lead.age >= BIRTH_HOLD - 1e-9 and
          lead.range_rate <= PARK_HOLD_MAX_OPENING and
          lead.range <= gap_range(v_ego + lead.range_rate, v_ego, gap) + PARK_HOLD_MARGIN)


def birth_range(accel: float, v_ego: float, follow: np.ndarray, gap: int) -> float:
  # the following gap for the lead's speed once it closes as accel needs: bisect, as the gap shrinks as it closes faster
  lo, hi = GAP, gap_range(v_ego - FOLLOW_CLOSING_BP[0], v_ego, gap)
  while hi - lo > 0.01:
    mid = (lo + hi) / 2
    if gap_range(v_ego - closing_speed(accel, v_ego, mid, follow), v_ego, gap) > mid:
      lo = mid
    else:
      hi = mid
  return (lo + hi) / 2


def lead_request(accel: float, v_ego: float, v_cruise: float, last: Lead | None, gap: int = 3,
                 override: bool = False, engaged: bool = True, bias: float = 0.0) -> Lead | None:
  # the lead this frame at the driver's gap setting (1 to 4), while the gas is pressed with override; None where no lead
  # can be born. Asked for no less than the set-speed term, it is parked: placed for that term plus PARK_MARGIN, coming
  # no nearer. Disengaged, it is parked as if set at the truck's own speed. bias corrects only the FOLLOW_TABLE lookup
  # above LOW_SPEED, never the low-speed kinematic mode or the set-speed parking decision
  if not engaged:
    accel, v_cruise = 0.0, v_ego
  set_speed = set_speed_accel(v_ego, v_cruise)
  park = accel >= set_speed
  if park:
    accel = set_speed + PARK_MARGIN
  follow_cmd = accel - (bias if engaged else 0.0)
  follow = following(v_ego, gap)
  if last is not None and not engaged:
    if last.range_rate < -PARK_MAX_CLOSING:
      return None
    # slowing disengaged below LOW_SPEED behind a stale far parked lead: immediately re-birth closer (0 ms silence)
    if (DISENGAGED_BIRTH_SPEED <= v_ego < LOW_SPEED and last.age >= BIRTH_HOLD - 1e-9 and
        last.range_rate <= PARK_HOLD_MAX_OPENING and not lead_holds(last, v_ego, gap)):
      last = None
  if last is None:
    if v_ego < BIRTH_SPEED:
      # engaged cannot birth with a positive range rate (Ford ACC would accelerate); disengaged (ACC off) can earn the
      # camera's >7.5 m/s permanent track-protection flag using an opening birth down to DISENGAGED_BIRTH_SPEED
      if engaged or v_ego < DISENGAGED_BIRTH_SPEED:
        return None
      birth_rr = min(BIRTH_SPEED - v_ego, MAX_RANGE_RATE)
      birth_travel = birth_rr * BIRTH_HOLD + 0.5 * birth_rr * birth_rr / (RANGE_RATE_OPEN_STEP / DT_CTRL)
      rng = max(GAP, gap_range(v_ego, v_ego, gap) - birth_travel)
      return _clip(rng, birth_rr, 0.0, v_ego)
    # a new lead starts at the truck's own speed
    rng = birth_range(follow_cmd if v_ego >= LOW_SPEED else accel, v_ego, follow, gap)
    return _clip(rng, 0.0, 0.0, v_ego)

  age = last.age + DT_CTRL
  rng = last.range + last.range_rate * DT_CTRL
  if age < BIRTH_HOLD - 1e-9:
    return _clip(rng, last.range_rate, age, v_ego)

  if not engaged:
    # parked, never closing: above LOW_SPEED as for a set speed at the truck's own; below it, while the truck moves, it
    # opens up to the following gap for it, so a later engagement neither brakes for it nor closes up to it
    if v_ego >= LOW_SPEED:
      target = -min(closing_speed(accel, v_ego, rng, follow), 0.0)
    else:
      target = max(gap_range(v_ego, v_ego, gap) - rng, 0.0) / STOP_TIME if v_ego > 0.0 else 0.0
    target = max(target, last.v_ground - MAX_LEAD_DECEL * DT_CTRL - v_ego)
  elif override:
    target = 0.0
  elif v_ego < LOW_SPEED:
    # it moves as openpilot asks the truck to, never backward, and pulling away no more than PULL_AWAY_SPEED ahead
    ahead = min(PULL_AWAY_SPEED * float(np.clip(accel / PULL_AWAY_ACCEL, 0.0, 1.0)), max(0.0, (FAR_RANGE - rng) / STOP_TIME))
    v_ground = min(max(last.v_ground + accel * DT_CTRL, 0.0, v_ego - max(0.0, (rng - STOP_RANGE) / STOP_TIME)), v_ego + ahead)
    target = max(v_ground - v_ego, 0.0) if park else v_ground - v_ego
  else:
    closing = closing_speed(follow_cmd, v_ego, rng, follow)
    target = max(-(min(closing, 0.0) if park else closing), last.v_ground - MAX_LEAD_DECEL * DT_CTRL - v_ego)
  step_down = RANGE_RATE_OPEN_STEP if not engaged else RANGE_RATE_STEP
  range_rate = float(np.clip(target, last.range_rate - step_down, last.range_rate + RANGE_RATE_OPEN_STEP))
  if not engaged:
    range_rate = max(range_rate, 0.0)
  return _clip(rng, range_rate, age, v_ego)


def _clip(rng: float, range_rate: float, age: float, v_ego: float) -> Lead:
  range_rate = float(np.clip(range_rate, max(MIN_RANGE_RATE, -v_ego), MAX_RANGE_RATE))
  return Lead(float(np.clip(rng, MIN_RANGE, MAX_RANGE)), range_rate, age, v_ego + range_rate)


def arc_range(rng: float, v_ego: float, yaw_rate: float, orient: int = -1) -> float:
  # the farthest range up to rng at which the lead on the truck's own arc stays within MAX_AZIMUTH (no nearer than
  # MIN_RANGE): in a tight bend the lead comes nearer rather than leaving the arc, ARC_RANGE_RATE faster at most
  half_curvature = 0.5 * abs(orient * yaw_rate) / max(v_ego, AZIMUTH_MIN_SPEED)
  if half_curvature * rng <= MAX_AZIMUTH:
    return rng
  return max(MAX_AZIMUTH / half_curvature, rng - ARC_RANGE_RATE * DT_CTRL, MIN_RANGE)


def lead_azimuth(rng: float, v_ego: float, yaw_rate: float, orient: int = -1, last: float | None = None) -> float:
  # the lead sits on the truck's own arc, as a car ahead in a bend does; orient is the platform's radar mounting sign
  # (-1 on F-150/Bronco Sport/Mach-E/Ranger, +1 on Maverick/Explorer/Super Duty/Expedition/Mustang, 0 straight ahead).
  # From last, the azimuth sent the frame before, it moves at most MAX_AZIMUTH_RATE
  azimuth = float(np.clip(-orient * 0.5 * yaw_rate / max(v_ego, AZIMUTH_MIN_SPEED) * rng, -MAX_AZIMUTH, MAX_AZIMUTH))
  if last is not None:
    step = MAX_AZIMUTH_RATE * DT_CTRL
    azimuth = float(np.clip(azimuth, last - step, last + step))
  return azimuth


class LeadBias:
  def __init__(self):
    self.bias = 0.0
    self.gap: int | None = None
    self.history: deque[tuple[float, float, float]] = deque(maxlen=DOB_DELAY_FRAMES + 1)
    self.ref_filt: float | None = None

  def update(self, lead: Lead | None, accel: float, ford_accel: float, v_ego: float, v_cruise: float,
             gap: int, engaged: bool, override: bool = False) -> float:
    if gap != self.gap:
      self.bias = 0.0
      self.gap = gap
      self.history.clear()
      self.ref_filt = None
    if not engaged or override or lead is None or v_ego < LOW_SPEED or gap not in FOLLOW_TABLE:
      self.bias = max(0.0, self.bias)
      self.history.clear()
      self.ref_filt = None
      return self.bias

    if accel > 0.0 and self.bias < 0.0:
      # braking lead-decel feedforward vanishes on release; unwind negative braking bias quickly
      self.bias = min(0.0, self.bias * (1.0 - DT_CTRL / DOB_UNWIND_TAU))

    a_follow = follow_accel(lead.range, -lead.range_rate, following(v_ego, gap))
    a_set = set_speed_accel(v_ego, v_cruise)
    self.history.append((a_follow, a_set, lead.age))
    if len(self.history) > DOB_DELAY_FRAMES:
      a_f, a_s, age = self.history[0]
      a_nom = min(a_f, a_s)
      if self.ref_filt is None:
        self.ref_filt = a_nom
      else:
        self.ref_filt += (DT_CTRL / DOB_LAG_TAU) * (a_nom - self.ref_filt)
      if (age >= BIRTH_HOLD - 1e-9 and a_s >= a_f + 0.1 and ford_accel < a_s - 0.1 and
          DOB_MIN_FORD_ACCEL < ford_accel < DOB_MAX_FORD_ACCEL):
        err = ford_accel - self.ref_filt
        self.bias = float(np.clip(self.bias + (DT_CTRL / DOB_TAU) * (err - self.bias), -DOB_MAX, DOB_MAX))
      elif (self.bias < 0.0 and age >= BIRTH_HOLD - 1e-9 and accel < a_s and
            ford_accel > accel + 0.1 and DOB_MIN_FORD_ACCEL < ford_accel < DOB_MAX_FORD_ACCEL):
        # negative bias pushed follow_cmd into the set-speed ceiling while still under-braking: unwind
        self.bias = min(0.0, self.bias * (1.0 - DT_CTRL / DOB_UNWIND_TAU))
    return self.bias


class LostLead:
  def __init__(self):
    self.lead_frames = 0
    self.above_frames = 0
    self.below_frames = 0
    self.against_frames = 0
    self.with_frames = 0
    self.accel_history: deque[float] = deque(maxlen=LOST_LEAD_DELAY_FRAMES + 1)

  def update(self, lead_sent: bool, accel: float, ford_accel: float, v_ego: float, v_cruise: float,
             override: bool = False) -> bool:
    # with override (the gas pressed) nothing counts
    if not lead_sent:
      self.lead_frames = 0
      self.accel_history.clear()
    else:
      self.lead_frames += 1
      self.accel_history.append(accel)
    armed = lead_sent and not override and self.lead_frames >= LOST_LEAD_ARMING_FRAMES
    accel_delayed = self.accel_history[0] if self.accel_history else accel

    ford_min = min(LOST_LEAD_FORD_MIN, set_speed_accel(v_ego, v_cruise) - LOST_LEAD_MARGIN)
    if v_ego < LOW_SPEED:
      coast = v_ego >= LOST_LEAD_COAST_SPEED and accel_delayed < LOST_LEAD_LOW_SPEED_SLOW
      ford_min = max(ford_min, LOST_LEAD_LOW_SPEED_COAST if coast else LOST_LEAD_LOW_SPEED_ACCEL)
    self.above_frames, self.below_frames = self._count(armed and ford_accel > accel_delayed + LOST_LEAD_MARGIN and ford_accel > ford_min,
                                                       self.above_frames, self.below_frames)
    # a request above fast_min while openpilot asks to slow
    fast_min = LOST_LEAD_FAST_ACCEL if v_ego >= LOST_LEAD_COAST_SPEED else LOST_LEAD_LOW_SPEED_ACCEL
    self.against_frames, self.with_frames = self._count(armed and accel_delayed < 0.0 and accel < 0.0 and ford_accel > fast_min,
                                                        self.against_frames, self.with_frames)
    return self.above_frames >= LOST_LEAD_FRAMES or self.against_frames >= LOST_LEAD_FAST_FRAMES

  @staticmethod
  def _count(on: bool, frames: int, off_frames: int) -> tuple[int, int]:
    if on:
      return frames + 1, 0
    off_frames += 1
    return (0 if off_frames > LOST_LEAD_BRIDGE_FRAMES else frames), off_frames
