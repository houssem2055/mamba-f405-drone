using UnityEngine;

/// <summary>
/// MAMBA F405 6-DOF Realistic Quad-X Drone Physics Controller for Unity
/// Attach to a Drone GameObject with a Rigidbody (Mass = 0.65 kg).
/// </summary>
[RequireComponent(typeof(Rigidbody))]
public class MambaDroneController : MonoBehaviour
{
    [Header("Physical Parameters (Matched with MATLAB init_drone_parameters.m)")]
    public float massKg = 0.65f;
    public float maxThrustN = 22.0f;
    public float tiltLimitDeg = 45.0f;
    public float kpAngle = 6.0f;
    public float kpRate = 0.13f;
    public float kdRate = 0.0014f;

    [Header("Hurricane / Wind Disturbance")]
    public Vector3 windForceN = Vector3.zero;

    private Rigidbody _rb;

    void Start()
    {
        _rb = GetComponent<Rigidbody>();
        _rb.mass = massKg;
        _rb.angularDamping = 0.5f;
    }

    void FixedUpdate()
    {
        float throttle = Mathf.Clamp01(Input.GetAxis("Vertical") * 0.5f + 0.5f);
        float rollCmd = Input.GetAxis("Horizontal") * tiltLimitDeg * Mathf.Deg2Rad;
        float pitchCmd = 0f;

        Vector3 euler = transform.localEulerAngles;
        float rollRad = Mathf.DeltaAngle(0f, euler.z) * Mathf.Deg2Rad;
        float pitchRad = Mathf.DeltaAngle(0f, euler.x) * Mathf.Deg2Rad;

        float rollRateDes = kpAngle * (rollCmd - rollRad);
        float pitchRateDes = kpAngle * (pitchCmd - pitchRad);

        Vector3 localAngVel = transform.InverseTransformDirection(_rb.angularVelocity);
        float tauRoll = kpRate * (rollRateDes - localAngVel.z) - kdRate * localAngVel.z;
        float tauPitch = kpRate * (pitchRateDes - localAngVel.x) - kdRate * localAngVel.x;

        // Apply upward thrust + stabilizing torques + external wind
        _rb.AddRelativeForce(Vector3.up * (throttle * maxThrustN));
        _rb.AddRelativeTorque(new Vector3(tauPitch * 10f, 0f, tauRoll * 10f));
        _rb.AddForce(windForceN);
    }
}
