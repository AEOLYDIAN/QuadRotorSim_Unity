using UnityEngine;

namespace Quadrotor6DOF.Propulsion
{
    public sealed class MotorMixer
    {
        public readonly Motor[] Motors = new Motor[4];
        public readonly float[] Commands = new float[4];

        public MotorMixer()
        {
            // X-config: 0=FL, 1=FR, 2=RL, 3=RR
            float[] dirs = { 1f, -1f, -1f, 1f };
            for (int i = 0; i < 4; i++)
            {
                Motors[i] = new Motor { spinDirection = dirs[i] };
            }
        }

        public void SetNormalizedCommands(float fl, float fr, float rl, float rr)
        {
            float[] raw = { fl, fr, rl, rr };
            float minVal = Mathf.Min(raw[0], Mathf.Min(raw[1], Mathf.Min(raw[2], raw[3])));
            float maxVal = Mathf.Max(raw[0], Mathf.Max(raw[1], Mathf.Max(raw[2], raw[3])));

            if (minVal < 0f)
            {
                float shift = -minVal;
                for (int i = 0; i < 4; i++) raw[i] += shift;
                maxVal += shift;
            }
            if (maxVal > 1f)
            {
                float scale = 1f / maxVal;
                for (int i = 0; i < 4; i++) raw[i] *= scale;
            }

            for (int i = 0; i < 4; i++) Commands[i] = Mathf.Clamp01(raw[i]);
        }

        public void Step(float dt, float groundEffectMultiplier = 1f)
        {
            for (int i = 0; i < 4; i++) Motors[i].Step(Commands[i], dt);
            _groundMultiplier = Mathf.Max(0.1f, groundEffectMultiplier);
        }

        private float _groundMultiplier = 1f;

        public void ComputeWrench(float armLength, out float totalThrustN, out Vector3 torqueBodyNm)
        {
            float[] t = new float[4];
            totalThrustN = 0f;
            float yaw = 0f;

            for (int i = 0; i < 4; i++)
            {
                t[i] = Motors[i].ThrustN * _groundMultiplier;
                totalThrustN += t[i];
                yaw += Motors[i].ReactionYawTorqueNm * _groundMultiplier;
            }

            float d = armLength * 0.70710678f; // cos(45 deg) for X-frame
            // 0=FL (+x, +z), 1=FR (-x, +z), 2=RL (+x, -z), 3=RR (-x, -z)
            float roll = d * ((t[1] + t[3]) - (t[0] + t[2]));
            float pitch = d * ((t[0] + t[1]) - (t[2] + t[3]));

            torqueBodyNm = new Vector3(pitch, yaw, roll);
        }
    }
}