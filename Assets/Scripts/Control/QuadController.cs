using Quadrotor6DOF.Core;
using UnityEngine;

namespace Quadrotor6DOF.Control
{
    public sealed class QuadController : MonoBehaviour
    {
        [Header("Target")]
        [SerializeField] private SimulationEngine engine;
        [SerializeField] private Vector3 targetPosition = new Vector3(0f, 1.5f, 0f);
        [SerializeField] private float targetYawDeg = 0f;

        [Header("Limits")]
        [SerializeField] private float maxTiltDeg = 20f;
        [SerializeField] private float hoverThrottle01 = 0.56f;

        [Header("Altitude PID")]
        [SerializeField] private Vector3 altPid = new Vector3(1.8f, 0.4f, 1.2f);

        [Header("Position -> Tilt PID")]
        [SerializeField] private Vector3 posPid = new Vector3(0.45f, 0.02f, 0.35f);

        [Header("Attitude / Rate PIDs (Pitch, Yaw, Roll)")]
        [SerializeField] private Vector3 attKp = new Vector3(4.5f, 2.5f, 4.5f);
        [SerializeField] private Vector3 rateKd = new Vector3(0.6f, 0.4f, 0.6f);

        private PidController _zPid;
        private PidController _xPid;
        private PidController _fwdPid;

        private float _pitchIntegral;
        private float _yawIntegral;
        private float _rollIntegral;

        private void Awake()
        {
            if (engine == null)
                engine = GetComponent<SimulationEngine>();

            _zPid = new PidController(altPid.x, altPid.y, altPid.z, -0.45f, 0.45f, 2f);
            _xPid = new PidController(posPid.x, posPid.y, posPid.z, -maxTiltDeg, maxTiltDeg, 10f);
            _fwdPid = new PidController(posPid.x, posPid.y, posPid.z, -maxTiltDeg, maxTiltDeg, 10f);
        }

        public void ResetController()
        {
            _zPid?.Reset();
            _xPid?.Reset();
            _fwdPid?.Reset();
            _pitchIntegral = 0f;
            _yawIntegral = 0f;
            _rollIntegral = 0f;
        }

        private void FixedUpdate()
        {
            if (engine == null || engine.Model == null) return;

            float dt = Time.fixedDeltaTime;
            if (dt <= 0f) return;

            StateVector s = engine.CurrentState;

            // 1. Altitude -> throttle offset around hover
            float dThrottle = _zPid.Step(targetPosition.y, s.position.y, dt);
            float throttle = Mathf.Clamp01(hoverThrottle01 + dThrottle);

            // 2. World XY error -> desired body tilt (deg)
            // Note: align sign conventions with your MotorMixer X-frame axes before aggressive tuning.
            float errX = targetPosition.x - s.position.x;
            float errZ = targetPosition.z - s.position.z;

            // Rotate horizontal error into current yaw frame
            float yawRad = Mathf.Deg2Rad * targetYawDeg;
            float cosY = Mathf.Cos(yawRad);
            float sinY = Mathf.Sin(yawRad);
            float bodyRightErr = errX * cosY - errZ * sinY;
            float bodyFwdErr = errX * sinY + errZ * cosY;

            float desiredRollDeg = _xPid.Step(0f, -bodyRightErr, dt);
            float desiredPitchDeg = _fwdPid.Step(0f, -bodyFwdErr, dt);

            // 3. Attitude errors (body-frame Euler approximation for baseline hover)
            Vector3 euler = s.attitude.eulerAngles;
            float pitchErr = Mathf.DeltaAngle(WrapAngle(euler.x), desiredPitchDeg);
            float yawErr = Mathf.DeltaAngle(WrapAngle(euler.y), targetYawDeg);
            float rollErr = Mathf.DeltaAngle(WrapAngle(euler.z), desiredRollDeg);

            _pitchIntegral = Mathf.Clamp(_pitchIntegral + pitchErr * dt * 0.05f, -0.3f, 0.3f);
            _yawIntegral = Mathf.Clamp(_yawIntegral + yawErr * dt * 0.05f, -0.3f, 0.3f);
            _rollIntegral = Mathf.Clamp(_rollIntegral + rollErr * dt * 0.05f, -0.3f, 0.3f);

            // Convert angular velocity to deg/s for rate damping
            Vector3 omegaDeg = s.angularRate * Mathf.Rad2Deg;

            float pitchCmd = (attKp.x * Mathf.Deg2Rad * pitchErr) + _pitchIntegral - (rateKd.x * Mathf.Deg2Rad * omegaDeg.x);
            float yawCmd = (attKp.y * Mathf.Deg2Rad * yawErr) + _yawIntegral - (rateKd.y * Mathf.Deg2Rad * omegaDeg.y);
            float rollCmd = (attKp.z * Mathf.Deg2Rad * rollErr) + _rollIntegral - (rateKd.z * Mathf.Deg2Rad * omegaDeg.z);

            // 4. Send to mixer (thrust, pitch, yaw, roll)
            engine.Model.Mixer.SetNormalizedCommands(throttle, pitchCmd, yawCmd, rollCmd);

            
        }

        private static float WrapAngle(float angleDeg)
        {
            angleDeg %= 360f;
            if (angleDeg > 180f) angleDeg -= 360f;
            if (angleDeg < -180f) angleDeg += 360f;
            return angleDeg;
        }
    }
}