using Quadrotor6DOF.Core;
using UnityEngine;

namespace Quadrotor6DOF.Visualization
{
    public sealed class QuadPoseView : MonoBehaviour
    {
        [Header("Simulation Source")]
        [SerializeField] private SimulationEngine engine;

        [Header("Optional Rotor Meshes (0=FL, 1=FR, 2=RL, 3=RR)")]
        [SerializeField] private Transform[] rotors = new Transform[4];
        [SerializeField] private float maxVisualSpinDegPerSec = 3600f;

        private void Awake()
        {
            if (engine == null)
                engine = GetComponentInParent<SimulationEngine>();
        }

        private void LateUpdate()
        {
            if (engine == null) return;

            StateVector state = engine.CurrentState;
            transform.SetPositionAndRotation(state.position, state.attitude);

            if (engine.Model == null) return;

            float dt = Time.deltaTime;
            for (int i = 0; i < rotors.Length && i < 4; i++)
            {
                if (rotors[i] == null) continue;

                var motor = engine.Model.Mixer.Motors[i];
                float deg = motor.OmegaNormalized * motor.spinDirection * maxVisualSpinDegPerSec * dt;
                rotors[i].Rotate(Vector3.up, deg, Space.Self);
            }
        }
    }
}