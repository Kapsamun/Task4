using UnityEngine;

[RequireComponent(typeof(Rigidbody))]
public class CarSuspension : MonoBehaviour
{
    [SerializeField] private GameObject _wheelPrefab;
    [SerializeField] private Transform _wheelsParent;
    [SerializeField] private Vector2 _frontWheelDistance = new Vector2(2, 2);
    [SerializeField] private Vector2 _rearWheelDistance = new Vector2(2, 2);
    private Rigidbody _rb;
    private GameObject[] _wheelPrefabs = new GameObject[4];
    private Vector3[] _wheels = new Vector3[4];
    private Vector3[] _suspensionForce = new Vector3[4];
    private Vector3[] _tractionForce = new Vector3[4];

    private float _maxSuspentionLength = 1f;
    private float _maxTraction = 240f;
    private float _traction = 120f;
    private float _rpm = 0;
    private float _suspentionMultiplier = 320f;

    private void Awake()
    {
        _rb = GetComponent<Rigidbody>();

        _suspentionMultiplier = _suspentionMultiplier / _maxSuspentionLength;

        for (int i = 0; i < 4; i++)
        {
            _wheelPrefabs[i] = Instantiate(_wheelPrefab, _wheels[i], Quaternion.identity);
            _wheelPrefabs[i].transform.parent = _wheelsParent;
        }
    }

    private void Update()
    {
        // 0 - FR, 1 - FL, 2 - RR, 3 - RL
        _wheels[0] = transform.right * _frontWheelDistance.x + transform.forward * _frontWheelDistance.y;
        _wheels[1] = transform.right * -_frontWheelDistance.x + transform.forward * _frontWheelDistance.y;
        _wheels[2] = transform.right * _rearWheelDistance.x + transform.forward * -_rearWheelDistance.y;
        _wheels[3] = transform.right * -_rearWheelDistance.x + transform.forward * -_rearWheelDistance.y;

        for (int i = 0; i < 4; i++)
        {
            KartController.Instance.wheelDistances[i] = _wheelPrefabs[i].GetComponent<WheelRaycast>().distanceToGround;

            if (i == 0 || i == 1) _wheelPrefabs[i].transform.eulerAngles = new Vector3(transform.eulerAngles.x, transform.eulerAngles.y + Input.GetAxisRaw("Horizontal") * 45f, transform.eulerAngles.z);
            else _wheelPrefabs[i].transform.rotation = transform.rotation;

            _rpm += Input.GetAxisRaw("Vertical") * Time.deltaTime;
            _rpm -= ((_rpm * Mathf.PI) + -transform.InverseTransformDirection(_rb.linearVelocity).z) * Time.deltaTime * 0.1f;

            RaycastHit hit;
            Physics.Raycast(transform.position + _wheels[i], -transform.up, out hit, _maxSuspentionLength);

            if (hit.collider != null)
            {
                _wheelPrefabs[i].transform.position = hit.point + transform.up * 0.5f;
                _wheelPrefabs[i].transform.GetChild(0).Rotate(0, -_rpm, 0, Space.Self);

                _suspensionForce[i] = transform.up * (Mathf.Clamp(_maxSuspentionLength - hit.distance, 0, 3) * _suspentionMultiplier);

                if (KartController.Instance != null)
                {
                    float suspensionForceMagnitude = _suspensionForce[i].magnitude;
                    KartController.Instance.SetSuspensionForce(i, suspensionForceMagnitude);

                    float compressionPercent = hit.collider != null
                        ? Mathf.Clamp01((_maxSuspentionLength - hit.distance) / _maxSuspentionLength) * 100f
                        : 0f;
                    KartController.Instance.SetSuspensionCompression(i, compressionPercent);
                }

                _tractionForce[i] = Vector3.ClampMagnitude(_traction
                    * (transform.right * -transform.InverseTransformDirection(_rb.linearVelocity).x + transform.forward
                    * ((_rpm * Mathf.PI) + -transform.InverseTransformDirection(_rb.linearVelocity).z)), _maxTraction);

                if (i == 0 || i == 1) _tractionForce[i] = Quaternion.AngleAxis(45 * Input.GetAxisRaw("Horizontal"), Vector3.up) * _tractionForce[i];

                _rb.AddForceAtPosition((_tractionForce[i] + _suspensionForce[i]) * Time.deltaTime, hit.point);
            }
            else
            {
                _wheelPrefabs[i].transform.position = transform.position + _wheels[i] - transform.up * (_maxSuspentionLength - 0.5f);
            }
        }
    }
}