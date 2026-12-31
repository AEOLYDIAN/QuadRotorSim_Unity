using System;
using UnityEngine;

namespace Quadrotor6DOF.Dynamics
{
    [Serializable]
    public struct MassProperties
    {
        public float mass;          // kg
        public Vector3 inertiaDiag; // (Ixx, Iyy, Izz) kg*m^2
        public float armLength;     // m
        public float gravity;       // m/s^2 (positive magnitude)

        public static MassProperties DefaultQuad() => new MassProperties
        {
            mass = 1.2f,
            inertiaDiag = new Vector3(0.015f, 0.015f, 0.025f),
            armLength = 0.25f,
            gravity = 9.81f
        };
    }
}