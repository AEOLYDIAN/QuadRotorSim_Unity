using UnityEngine;

namespace Quadrotor6DOF.Control
{
    public sealed class PidController
    {
        public float kp;
        public float ki;
        public float kd;
        public float outputMin;
        public float outputMax;
        public float integralLimit;

        private float _integral;
        private float _prevError;
        private bool _hasPrev;

        public PidController(
            float kp,
            float ki,
            float kd,
            float outputMin = float.NegativeInfinity,
            float outputMax = float.PositiveInfinity,
            float integralLimit = 10f)
        {
            this.kp = kp;
            this.ki = ki;
            this.kd = kd;
            this.outputMin = outputMin;
            this.outputMax = outputMax;
            this.integralLimit = Mathf.Abs(integralLimit);
        }

        public void Reset()
        {
            _integral = 0f;
            _prevError = 0f;
            _hasPrev = false;
        }

        public float Step(float setpoint, float measurement, float dt)
        {
            if (dt <= 0f) return 0f;

            float error = setpoint - measurement;

            _integral = Mathf.Clamp(_integral + error * dt, -integralLimit, integralLimit);

            float derivative = 0f;
            if (_hasPrev)
            {
                derivative = (error - _prevError) / dt;
            }
            else
            {
                _hasPrev = true;
            }

            _prevError = error;

            float raw = kp * error + ki * _integral + kd * derivative;
            return Mathf.Clamp(raw, outputMin, outputMax);
        }
    }
}