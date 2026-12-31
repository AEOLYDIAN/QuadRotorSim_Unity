using UnityEngine;

namespace Quadrotor6DOF.Core
{
    [System.Serializable]
    public struct StateVector
    {
        public Vector3 position;
        public Vector3 velocity;
        public Quaternion attitude;
        public Vector3 angularRate;
    }
}