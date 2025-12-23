using System.Collections;
using UnityEngine;
using UnityEngine.InputSystem;

[RequireComponent(typeof(Rigidbody))]
public class KartController : MonoBehaviour
{
    public static KartController Instance;

    [Header("Physics parameters")]
    [SerializeField] private float _gravity = 9.81f;

    [Header("Wheels")]
    [SerializeField] private Transform _wheelsParent;
    private Transform _frontLeftWheel;
    private Transform _frontRightWheel;
    private Transform _rearLeftWheel;
    private Transform _rearRightWheel;

    [Header("Weight distribution")]
    [Range(0f, 1f)]
    [SerializeField] private float _frontAxleShare = 0.5f;

    [Header("Steering")]
    [SerializeField] private float _maxSteerAngle = 30f;

    [Header("Input Actions")]
    [SerializeField] private InputActionReference _moveActionRef;
    [SerializeField] private InputActionReference _handbrakeActionRef;
    [SerializeField] private InputActionAsset _inputActions;

    [Header("Engine")]
    [SerializeField] private KartEngine _engine;
    [SerializeField] private float _gearRatio = 8f;
    [SerializeField] private float _drivetrainEfficiency = 0.9f;
    [SerializeField] private float _wheelRadius = 0.3f;

    [Header("Rolling resistance")]
    [SerializeField] private float _rollingResistance = 0.5f;
    [SerializeField] private float _handbrakeRollingMultiplier = 3f;

    [Header("Tyre friction")]
    [SerializeField] private float _frictionCoefficient = 1.0f;
    [SerializeField] private float _frontLateralStiffness = 80f;
    [SerializeField] private float _rearLateralStiffness = 100f;

    [Header("Handbrake tyre settings")]
    [SerializeField] private float _rearLateralStiffnessWithHandbrake = 0f;

    [Header("Ground Check")]
    [SerializeField] private Vector3 _groundRayOffset = new Vector3(0, 0.5f, 0);
    public LayerMask groundLayer;
    public float groundRayLength = 1.5f;

    [Header("Aerodynamics")]
    [SerializeField] private float _dragCoefficient = 0.5f;
    [SerializeField] private float _frontalArea = 2.5f;
    [SerializeField] private float _downforceCoefficient = 0.8f;
    [SerializeField] private float _airDensity = 1.225f;

    private Rigidbody _rb;

    private float _frontLeftNormalForce;
    private float _frontRightNormalForce;
    private float _rearLeftNormalForce;
    private float _rearRightNormalForce;

    [HideInInspector] public float[] wheelDistances = new float[4];
    private float[] _suspensionForces = new float[4];
    private float[] _suspensionCompressions = new float[4];

    private Quaternion _frontLeftInitialLocalRot;
    private Quaternion _frontRightInitialLocalRot;

    private float _throttleInput;
    private float _steerInput;
    private bool _handbrakePressed;

    public bool IsGrounded { get; private set; }

    public float SpeedMs
    {
        get
        {
            if (_rb) return _rb.linearVelocity.magnitude;
            else return 0f;
        }
    }

    public float SpeedKph => SpeedMs * 3.6f;

    public float FrontAxleFy { get; private set; }
    public float RearAxleFx { get; private set; }

    public float FrontLeftVLat { get; private set; }
    public float FrontRightVLat { get; private set; }
    public float RearLeftVLat { get; private set; }
    public float RearRightVLat { get; private set; }

    private void Awake()
    {
        if (Instance == null)
            Instance = this;

        _rb = GetComponent<Rigidbody>();
    }

    private void OnEnable()
    {
        InputActionMap actionMap = _inputActions.FindActionMap("Kart");
        actionMap.Enable();

        if (_moveActionRef && _moveActionRef.action != null)
            _moveActionRef.action.Enable();

        if (_handbrakeActionRef && _handbrakeActionRef.action != null)
            _handbrakeActionRef.action.Enable();
    }

    private void Start()
    {
        StartCoroutine(EnableInput());

        if (_frontLeftWheel)
            _frontLeftInitialLocalRot = _frontLeftWheel.localRotation;

        if (_frontRightWheel)
            _frontRightInitialLocalRot = _frontRightWheel.localRotation;

        ComputeStaticWheelLoads();

        AttachWheels();
    }

    private void FixedUpdate()
    {
        if (!_rb)
            return;

        UpdateGround();

        if (IsGrounded)
        {
            FrontAxleFy = 0f;
            RearAxleFx = 0f;

            float speedAlongForward = Vector3.Dot(_rb.linearVelocity, transform.forward);

            float throttleAbs = Mathf.Abs(_throttleInput);
            float engineTorque = 0f;
            if (_engine)
            {
                engineTorque = _engine.Simulate(
                    throttleAbs,
                    speedAlongForward,
                    Time.fixedDeltaTime
                );
            }

            float driveSign = Mathf.Sign(_throttleInput);

            float totalWheelTorque = engineTorque * _gearRatio * _drivetrainEfficiency;
            float wheelTorquePerRearWheel = totalWheelTorque * 0.5f;
            float driveForcePerRearWheel = _wheelRadius > 0.0001f
                ? driveSign * (wheelTorquePerRearWheel / _wheelRadius)
                : 0f;

            ApplyWheelForces(_frontLeftWheel, _frontLeftNormalForce, false, false, 0f, out float flFy, out float flVLat);
            ApplyWheelForces(_frontRightWheel, _frontRightNormalForce, false, false, 0f, out float frFy, out float frVLat);

            ApplyWheelForces(_rearLeftWheel, _rearLeftNormalForce, true, true, driveForcePerRearWheel, out float rlFy, out float rlVLat);
            ApplyWheelForces(_rearRightWheel, _rearRightNormalForce, true, true, driveForcePerRearWheel, out float rrFy, out float rrVLat);

            FrontAxleFy = flFy + frFy;

            FrontLeftVLat = flVLat;
            FrontRightVLat = frVLat;
            RearLeftVLat = rlVLat;
            RearRightVLat = rrVLat;
        }
        else
        {
            Aerodynamics();
        }
    }

    private void Update()
    {
        ReadInput();
        RotateFrontWheels();
    }

    private void OnGUI()
    {
        const int lineHeight = 28;
        const int columnWidth = 350;
        int line = 0;

        GUI.color = Color.red;
        GUI.skin.label.fontSize = 14;

        void Label(string text)
        {
            GUI.Label(new Rect(10, 10 + line * lineHeight, columnWidth, lineHeight), text);
            line++;
        }

        Label($"Speed: {SpeedMs:F2} m/s  ({SpeedKph:F1} km/h)");
        Label($"Engine RPM: {_engine.CurrentRpm:F0}");
        Label($"Engine Torque: {_engine.CurrentTorque:F1} Nm");
        Label($"Distance to ground:");
        Label($"  FR = {wheelDistances[0] - 0.5f:F2},");
        Label($"  FL = {wheelDistances[1] - 0.5f:F2},");
        Label($"  RR = {wheelDistances[2] - 0.5f:F2},");
        Label($"  RL = {wheelDistances[3] - 0.5f:F2}");
        Label("Suspension Forces (Spring/Damper/Total):");
        for (int i = 0; i < 4; i++)
        {
            string wheelName = i switch { 0 => "FR", 1 => "FL", 2 => "RR", 3 => "RL" };
            Label($"  {wheelName}: {GetSuspensionForce(i):F1} N");
        }

        Label("Suspension Compression:");
        for (int i = 0; i < 4; i++)
        {
            string wheelName = i switch { 0 => "FR", 1 => "FL", 2 => "RR", 3 => "RL" };
            Label($"  {wheelName}: {GetSuspensionCompression(i):F0}%");
        }

        float dragForce = 0.5f * _dragCoefficient * _frontalArea * _airDensity * SpeedMs * SpeedMs;
        Label($"Drag Force: {dragForce:F1} N");

        float downforce = 0.5f * _downforceCoefficient * _frontalArea * _airDensity * SpeedMs * SpeedMs;
        Label($"Downforce: {downforce:F1} N");

        Label($"Center of mass Y:  {_rb.centerOfMass.y:F2}");
    }

    private void AttachWheels()
    {
        _frontRightWheel = _wheelsParent.GetChild(0);
        _frontLeftWheel = _wheelsParent.GetChild(1);
        _rearRightWheel = _wheelsParent.GetChild(2);
        _rearLeftWheel = _wheelsParent.GetChild(3);
    }

    private void UpdateGround()
    {
        Vector3 rayStart = transform.position + _groundRayOffset;

        int raysHit = 0;
        Vector3[] rayOffsets = new Vector3[]
        {
            new Vector3(1f, 0, 1f),
            new Vector3(-1f, 0, 1f),
            new Vector3(1f, 0, -1f),
            new Vector3(-1f, 0, -1f)
        };

        foreach (Vector3 offset in rayOffsets)
        {
            if (Physics.Raycast(rayStart + offset * 0.5f, -transform.up, groundRayLength, groundLayer))
            {
                raysHit++;
                Debug.DrawRay(rayStart + offset * 0.5f, -transform.up * groundRayLength, Color.red);
            }
        }

        IsGrounded = raysHit >= 2;
    }

    private void ComputeStaticWheelLoads()
    {
        if (!_rb)
            _rb = GetComponent<Rigidbody>();

        float mass = _rb.mass;
        float totalWeight = mass * _gravity;

        float frontWeight = totalWeight * _frontAxleShare;
        float rearWeight = totalWeight * (1f - _frontAxleShare);

        _frontLeftNormalForce = frontWeight * 0.5f;
        _frontRightNormalForce = frontWeight * 0.5f;

        _rearLeftNormalForce = rearWeight * 0.5f;
        _rearRightNormalForce = rearWeight * 0.5f;
    }

    private void ReadInput()
    {
        if (_moveActionRef && _moveActionRef.action != null)
        {
            Vector2 move = _moveActionRef.action.ReadValue<Vector2>();
            _steerInput = Mathf.Clamp(move.x, -1f, 1f);
            _throttleInput = Mathf.Clamp(move.y, -1f, 1f);
        }
        else
        {
            _steerInput = 0f;
            _throttleInput = 0f;
        }

        if (_handbrakeActionRef && _handbrakeActionRef.action != null)
        {
            float hb = _handbrakeActionRef.action.ReadValue<float>();
            _handbrakePressed = hb > 0.5f;
        }
        else
        {
            _handbrakePressed = false;
        }
    }

    private void RotateFrontWheels()
    {
        float steerAngle = _maxSteerAngle * _steerInput;
        Quaternion steerRotation = Quaternion.Euler(0f, steerAngle, 0f);

        if (_frontLeftWheel)
            _frontLeftWheel.localRotation = _frontLeftInitialLocalRot * steerRotation;

        if (_frontRightWheel)
            _frontRightWheel.localRotation = _frontRightInitialLocalRot * steerRotation;
    }

    private void ApplyWheelForces(
        Transform wheel,
        float normalForce,
        bool isDriven,
        bool isRear,
        float driveForceInput,
        out float fyOut,
        out float vLatOut)
    {
        fyOut = 0f;
        vLatOut = 0f;

        if (!wheel || !_rb)
            return;

        Vector3 wheelPos = wheel.position;
        Vector3 wheelForward = wheel.forward;
        Vector3 wheelRight = wheel.right;

        Vector3 v = _rb.GetPointVelocity(wheelPos);
        float vLong = Vector3.Dot(v, wheelForward);
        float vLat = Vector3.Dot(v, wheelRight);

        vLatOut = vLat;

        float Fx = 0f;
        float Fy = 0f;

        if (isDriven)
        {
            Fx += driveForceInput;
        }

        float rolling = _rollingResistance;

        if (isRear && _handbrakePressed)
        {
            rolling *= _handbrakeRollingMultiplier;
        }

        Fx += -rolling * vLong;

        float lateralStiffness;
        if (isRear) lateralStiffness = _rearLateralStiffness;
        else lateralStiffness = _frontLateralStiffness;

        if (isRear && _handbrakePressed)
        {
            lateralStiffness = _rearLateralStiffnessWithHandbrake;
        }

        Fy += -lateralStiffness * vLat;

        float frictionLimit = _frictionCoefficient * normalForce;
        float forceLength = Mathf.Sqrt(Fx * Fx + Fy * Fy);

        if (forceLength > frictionLimit && forceLength > 1e-6f)
        {
            float scale = frictionLimit / forceLength;
            Fx *= scale;
            Fy *= scale;
        }

        fyOut = Fy;

        Vector3 force = wheelForward * Fx + wheelRight * Fy;
        _rb.AddForceAtPosition(force, wheelPos, ForceMode.Force);

        if (isRear)
        {
            RearAxleFx += Vector3.Dot(force, transform.forward);
        }
    }

    private void Aerodynamics()
    {
        Vector3 currentUp = transform.up;

        if (Vector3.Angle(currentUp, Vector3.up) > 10f)
        {
            Vector3 correctionTorque = Vector3.Cross(currentUp, Vector3.up) * 1500f;
            _rb.AddTorque(correctionTorque);
        }
    }

    private IEnumerator EnableInput()
    {
        yield return new WaitForSeconds(0.1f);

        gameObject.SetActive(false);
        gameObject.SetActive(true);

        yield return null;
    }

    public void SetSuspensionForce(int wheelIndex, float force)
    {
        if (wheelIndex >= 0 && wheelIndex < 4)
            _suspensionForces[wheelIndex] = force;
    }

    public void SetSuspensionCompression(int wheelIndex, float compression)
    {
        if (wheelIndex >= 0 && wheelIndex < 4)
            _suspensionCompressions[wheelIndex] = compression;
    }

    private float GetSuspensionForce(int wheelIndex) => wheelIndex >= 0 && wheelIndex < 4 ? _suspensionForces[wheelIndex] : 0f;

    private float GetSuspensionCompression(int wheelIndex) => wheelIndex >= 0 && wheelIndex < 4 ? _suspensionCompressions[wheelIndex] : 0f;
}