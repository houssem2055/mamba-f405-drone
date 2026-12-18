using System;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using UnityEngine;

/// <summary>
/// MAMBA F405 Pro 6-DOF Quad-X Physics + Cascaded PID + Live Rust UDP Bridge (127.0.0.1:9005)
/// </summary>
[RequireComponent(typeof(Rigidbody))]
public class MambaDroneController : MonoBehaviour
{
    [Header("Live Rust GCS UDP Bridge")]
    public bool useExternalUdpTelemetry = false;
    public int udpPort = 9005;
    [Header("Airframe & Propulsion")]
    public float massKg = 0.65f;
    public float armLengthM = 0.125f;
    public float maxTotalThrustN = 24.0f;
    public Transform[] propellerMeshes = new Transform[4];

    [Header("Flight Mode & Cascaded PID")]
    public bool angleMode = true;
    public float maxTiltDeg = 45.0f;
    public float kpAngle = 6.0f;
    public float kpRate = 0.13f;
    public float kdRate = 0.0014f;
    public float kpYaw = 0.50f;

    [Header("Hurricane Wind Disturbance (Newtons)")]
    public Vector3 windForceN = Vector3.zero;
    public Vector3 windTorqueNm = Vector3.zero;

    [Header("Live Telemetry")]
    public float batteryVolts = 16.2f;
    public float[] motorOutputs = new float[4];

    private Rigidbody _rb;
    private float _throttle = 0.45f;
    private UdpClient _udp;
    private Thread _udpThread;
    private Vector3 _udpEulerDeg;

    void Start()
    {
        _rb = GetComponent<Rigidbody>();
        _rb.mass = massKg;
        _rb.linearDamping = 0.18f;
        _rb.angularDamping = 0.45f;

        if (useExternalUdpTelemetry)
        {
            _udp = new UdpClient(udpPort);
            _udpThread = new Thread(() =>
            {
                IPEndPoint ep = new IPEndPoint(IPAddress.Any, udpPort);
                while (_udp != null)
                {
                    try
                    {
                        byte[] data = _udp.Receive(ref ep);
                        string[] p = Encoding.UTF8.GetString(data).Split(',');
                        if (p.Length >= 3)
                        {
                            float.TryParse(p[1], out float pitch);
                            float.TryParse(p[2], out float yaw);
                            float.TryParse(p[0], out float roll);
                            _udpEulerDeg = new Vector3(pitch, yaw, -roll);
                        }
                    }
                    catch { break; }
                }
            });
            _udpThread.IsBackground = true;
            _udpThread.Start();
        }
    }

    void OnDestroy() { _udp?.Close(); _udp = null; }

    void Update()
    {
        if (Input.GetKey(KeyCode.Space)) _throttle = Mathf.Clamp01(_throttle + Time.deltaTime * 0.5f);
        if (Input.GetKey(KeyCode.LeftShift)) _throttle = Mathf.Clamp01(_throttle - Time.deltaTime * 0.5f);

        for (int i = 0; i < propellerMeshes.Length; i++)
        {
            if (propellerMeshes[i] != null)
            {
                float dir = (i == 0 || i == 3) ? 1f : -1f;
                propellerMeshes[i].Rotate(Vector3.up, dir * (600f + motorOutputs[i] * 1800f) * Time.deltaTime);
            }
        }
    }

    void FixedUpdate()
    {
        if (useExternalUdpTelemetry)
        {
            transform.localEulerAngles = _udpEulerDeg;
            return;
        }
        float rollIn = Input.GetAxis("Horizontal");
        float pitchIn = Input.GetAxis("Vertical");
        float yawIn = (Input.GetKey(KeyCode.E) ? 1f : 0f) - (Input.GetKey(KeyCode.Q) ? 1f : 0f);

        Vector3 euler = transform.localEulerAngles;
        float rollRad = Mathf.DeltaAngle(0f, euler.z) * Mathf.Deg2Rad;
        float pitchRad = Mathf.DeltaAngle(0f, euler.x) * Mathf.Deg2Rad;

        Vector3 angVel = transform.InverseTransformDirection(_rb.angularVelocity);
        float pDes = angleMode ? kpAngle * (-rollIn * maxTiltDeg * Mathf.Deg2Rad - rollRad) : -rollIn * 4.5f;
        float qDes = angleMode ? kpAngle * (pitchIn * maxTiltDeg * Mathf.Deg2Rad - pitchRad) : pitchIn * 4.5f;
        float rDes = yawIn * 3.5f;

        float uRoll = kpRate * (pDes - angVel.z) - kdRate * angVel.z;
        float uPitch = kpRate * (qDes - angVel.x) - kdRate * angVel.x;
        float uYaw = kpYaw * (rDes - angVel.y);

        // Quad-X Motor Mixing
        motorOutputs[0] = Mathf.Clamp01(_throttle - uRoll - uPitch - uYaw);
        motorOutputs[1] = Mathf.Clamp01(_throttle - uRoll + uPitch + uYaw);
        motorOutputs[2] = Mathf.Clamp01(_throttle + uRoll - uPitch + uYaw);
        motorOutputs[3] = Mathf.Clamp01(_throttle + uRoll + uPitch - uYaw);

        float avgThrust = 0.25f * (motorOutputs[0] + motorOutputs[1] + motorOutputs[2] + motorOutputs[3]);
        _rb.AddRelativeForce(Vector3.up * (avgThrust * maxTotalThrustN));
        _rb.AddRelativeTorque(new Vector3(uPitch * 8f, uYaw * 4f, uRoll * 8f));
        _rb.AddForce(windForceN);
        _rb.AddTorque(windTorqueNm);

        batteryVolts = Mathf.Max(13.8f, batteryVolts - avgThrust * 0.002f * Time.fixedDeltaTime);
    }

    void OnGUI()
    {
        GUI.Box(new Rect(12, 12, 260, 105), "MAMBA F405 Unity 6-DOF HUD");
        GUI.Label(new Rect(22, 36, 240, 22), $"Throttle: {_throttle * 100f:F0}% | Vbat: {batteryVolts:F2}V");
        GUI.Label(new Rect(22, 58, 240, 22), $"Motors: {motorOutputs[0]:F2} | {motorOutputs[1]:F2} | {motorOutputs[2]:F2} | {motorOutputs[3]:F2}");
        GUI.Label(new Rect(22, 80, 240, 22), "Controls: WASD / Arrows, Space/Shift, Q/E");
    }
}
