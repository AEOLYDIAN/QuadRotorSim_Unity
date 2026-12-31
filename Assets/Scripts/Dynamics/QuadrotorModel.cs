using Quadrotor6DOF.Core;
using Quadrotor6DOF.Propulsion;
using UnityEngine;

namespace Quadrotor6DOF.Dynamics
{
    public sealed class QuadrotorModel
    {
        public MassProperties MassProps;
        public readonly MotorMixer Mixer = new MotorMixer();
        private readonly RigidBody6DOF _body;

        public Vector3 WorldWind { get; set; }
        public float DragCoeff { get; set; } = 0.12f;
        public float GroundEffectMultiplier { get; set; } = 1f;

        public QuadrotorModel(MassProperties massProps)
        {
            MassProps = massProps;
            _body = new RigidBody6DOF(in MassProps);
        }

        public StateVector Step(in StateVector state, float t, float dt)
        {
            Mixer.Step(dt, GroundEffectMultiplier);
            Mixer.ComputeWrench(MassProps.armLength, out float totalThrustN, out Vector3 torqueBodyNm);

            Vector3 thrustWorld = state.attitude * (Vector3.up * totalThrustN);
            Vector3 vRel = state.velocity - WorldWind;
            Vector3 dragWorld = -DragCoeff * vRel.magnitude * vRel;
            Vector3 totalForceWorld = thrustWorld + dragWorld;

            return RK4Integrator.Step(
                in state,
                t,
                dt,
                (in StateVector s, float _) => _body.ComputeDerivative(in s, totalForceWorld, torqueBodyNm));
        }
    }
}