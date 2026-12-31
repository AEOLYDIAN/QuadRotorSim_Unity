using System;
using UnityEngine;

namespace Quadrotor6DOF.Propulsion
{
    [Serializable]
    public sealed class Motor
    {
        public float maxThrustN = 12f;
        public float yawTorqueCoeff = 0.08f;
        public float spinDirection = 1f; // +1 or -1
        public float timeConstant = 0.04f;

        public float OmegaNormalized { get; private set; }
        public float FaultScale { get; set; } = 1f;

        public void Step(float command01, float dt)
        {
            float cmd = Mathf.Clamp01(command01);
            float alpha = timeConstant > 1e-4f ? 1f - Mathf.Exp(-dt / timeConstant) : 1f;
            OmegaNormalized = Mathf.Lerp(OmegaNormalized, cmd, alpha);
        }

        public float ThrustN => OmegaNormalized * OmegaNormalized * maxThrustN * Mathf.Clamp01(FaultScale);

        public float ReactionYawTorqueNm =>
            spinDirection * (OmegaNormalized * OmegaNormalized) * yawTorqueCoeff * Mathf.Clamp01(FaultScale);
    }
}