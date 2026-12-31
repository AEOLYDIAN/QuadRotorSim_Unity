using Quadrotor6DOF.Dynamics;
using UnityEngine;

namespace Quadrotor6DOF.Core
{
    public sealed class SimulationEngine : MonoBehaviour
    {
        [Header("Initial State")]
        public Vector3 initialPosition = new Vector3(0f, 1.5f, 0f);
        public float hoverThrottle01 = 0.65f;

        [Header("Environment & Faults")]
        public Vector3 worldWind = Vector3.zero;
        public float dragCoeff = 0.12f;
        public float groundEffectGain = 0.18f;
        public float rotorRadius = 0.22f;
        [Range(0f, 1f)] public float faultFL = 1f;
        [Range(0f, 1f)] public float faultFR = 1f;
        [Range(0f, 1f)] public float faultRL = 1f;
        [Range(0f, 1f)] public float faultRR = 1f;

        public StateVector CurrentState { get; private set; }
        public QuadrotorModel Model { get; private set; }
        public float SimTime { get; private set; }

        private void Awake()
        {
            MassProperties mp = MassProperties.DefaultQuad();
            Model = new QuadrotorModel(mp);

            CurrentState = new StateVector
            {
                position = initialPosition,
                velocity = Vector3.zero,
                attitude = Quaternion.identity,
                angularRate = Vector3.zero
            };

            Model.Mixer.SetNormalizedCommands(
                hoverThrottle01, hoverThrottle01, hoverThrottle01, hoverThrottle01);
        }

        private void FixedUpdate()
        {
            float dt = Time.fixedDeltaTime;

            Model.WorldWind = worldWind;
            Model.DragCoeff = dragCoeff;
            Model.GroundEffectMultiplier = ComputeGroundEffect(CurrentState.position.y);

            Model.Mixer.Motors[0].FaultScale = faultFL;
            Model.Mixer.Motors[1].FaultScale = faultFR;
            Model.Mixer.Motors[2].FaultScale = faultRL;
            Model.Mixer.Motors[3].FaultScale = faultRR;

            StateVector nextState = CurrentState;
            CurrentState = Model.Step(in nextState, SimTime, dt);
            SimTime += dt;
        }

        private float ComputeGroundEffect(float height)
        {
            float span = Mathf.Max(0.05f, 4f * rotorRadius);
            float ratio = Mathf.Clamp(Mathf.Max(0f, height) / span, 0f, 1f);
            float inv = 1f - ratio;
            return 1f + groundEffectGain * inv * inv;
        }
    }
}