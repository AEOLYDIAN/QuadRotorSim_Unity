using System;
using UnityEngine;

namespace Quadrotor6DOF.Core
{
    public static class RK4Integrator
    {
        public struct Derivative
        {
            public Vector3 dPos;
            public Vector3 dVel;
            public Vector3 omegaBody; // rad/s in body frame
            public Vector3 dOmega;
        }

        public delegate Derivative DerivativeFn(in StateVector state, float t);

        public static StateVector Step(in StateVector y, float t, float h, DerivativeFn f)
        {
            Derivative k1 = f(in y, t);
            StateVector s2 = Advance(in y, k1, 0.5f * h);

            Derivative k2 = f(in s2, t + 0.5f * h);
            StateVector s3 = Advance(in y, k2, 0.5f * h);

            Derivative k3 = f(in s3, t + 0.5f * h);
            StateVector s4 = Advance(in y, k3, h);

            Derivative k4 = f(in s4, t + h);

            StateVector outState = y;
            outState.position += (h / 6f) * (k1.dPos + 2f * k2.dPos + 2f * k3.dPos + k4.dPos);
            outState.velocity += (h / 6f) * (k1.dVel + 2f * k2.dVel + 2f * k3.dVel + k4.dVel);
            outState.angularRate += (h / 6f) * (k1.dOmega + 2f * k2.dOmega + 2f * k3.dOmega + k4.dOmega);

            Vector3 omegaAvg = (k1.omegaBody + 2f * k2.omegaBody + 2f * k3.omegaBody + k4.omegaBody) / 6f;
            outState.attitude = IntegrateQuaternion(y.attitude, omegaAvg, h);

            return outState;
        }

        private static StateVector Advance(in StateVector y, in Derivative k, float dt)
        {
            StateVector s = y;
            s.position += k.dPos * dt;
            s.velocity += k.dVel * dt;
            s.angularRate += k.dOmega * dt;
            s.attitude = IntegrateQuaternion(y.attitude, k.omegaBody, dt);
            return s;
        }

        private static Quaternion IntegrateQuaternion(Quaternion q, Vector3 omegaBody, float dt)
        {
            float angle = omegaBody.magnitude * dt;
            if (angle < 1e-7f) return Normalize(q);

            Vector3 axis = omegaBody / omegaBody.magnitude;
            Quaternion dq = Quaternion.AngleAxis(angle * Mathf.Rad2Deg, axis);
            return Normalize(q * dq);
        }

        private static Quaternion Normalize(Quaternion q)
        {
            float mag = Mathf.Sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
            return mag > 1e-6f
                ? new Quaternion(q.x / mag, q.y / mag, q.z / mag, q.w / mag)
                : Quaternion.identity;
        }
    }
}