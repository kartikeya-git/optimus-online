"""Rover 235 Mk II | zero-pose wheel mounting faces and outward axle angles.
Measurements are in millimetres and degrees. Front is negative Y.
"""
import math
# X, Y, Z, up angle, outside radius, overall tire section
wheels={10:(63.5,7,191,14,16.6,13.0),
        11:(48,7,75.6,8.5,17.0,12.8),
        12:(52,11.45,40.2,8.5,17.2,13.4)}
def direction(i):
    a=math.radians(wheels[i][3])
    return (math.cos(a),0,math.sin(a))
# outward centers relative to the +X side
hstations=[None,(0,0,155),(0,0,204),(0,0,139),(33,0,194),(55,0,163),(61,0,125),(12,0,139),(28,0,94),(45,0,23)]+[wheels[i][:3] for i in range(10,13)]
