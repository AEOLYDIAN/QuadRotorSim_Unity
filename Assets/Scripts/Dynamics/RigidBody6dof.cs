using Quadrotor6DOF.Core;
using UnityEngine;

namespace Quadrotor6DOF.Dynamics
{
    public sealed class RigidBody6DOF
    {
        private readonly MassProperties _mp;

        public RigidBody6DOF(in MassProperties mp) => _mp = mp;

        public RK4Integrator.Derivative ComputeDerivative(
            in StateVector state,
            Vector3 totalForceWorld,
            Vector3 totalTorqueBody)
        {
            float m = Mathf.Max(1e-4f, _mp.mass);
            Vector3 i = new Vector3(
                Mathf.Max(1e-5f, _mp.inertiaDiag.x),
                Mathf.Max(1e-5f, _mp.inertiaDiag.y),
                Mathf.Max(1e-5f, _mp.inertiaDiag.z));

            Vector3 gravityForce = Vector3.down * (m * _mp.gravity);
            Vector3 dVel = (totalForceWorld + gravityForce) / m;

            Vector3 w = state.angularRate;
            Vector3 gyroCross = new Vector3(
                (i.y - i.z) * w.y * w.z,
                (i.z - i.x) * w.z * w.x,
                (i.x - i.y) * w.x * w.y);

            Vector3 dOmega = new Vector3(
                (totalTorqueBody.x + gyroCross.x) / i.x,
                (totalTorqueBody.y + gyroCross.y) / i.y,
                (totalTorqueBody.z + gyroCross.z) / i.z);

            return new RK4Integrator.Derivative
            {
                dPos = state.velocity,
                dVel = dVel,
                omegaBody = w,
                dOmega = dOmega
            };
        }
    }
}