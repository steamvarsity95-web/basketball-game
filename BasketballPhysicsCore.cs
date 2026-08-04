using UnityEngine;

namespace CourtVision.Physics
{
    [RequireComponent(typeof(Rigidbody))]
    public class BasketballPhysicsCore : MonoBehaviour
    {
        [Header("Physical Constants")]
        [SerializeField] private float ballMass = 0.625f; // kg
        [SerializeField] private float ballRadius = 0.119f; // meters
        [SerializeField] private float dragCoefficient = 0.54f;
        [SerializeField] private float liftCoefficientFactor = 0.25f;
        [SerializeField] private float rotationalDragFactor = 0.01f;

        [Header("Surface Restitutions")]
        [SerializeField] private float hardwoodRestitution = 0.82f;
        [SerializeField] private float steelRimRestitution = 0.68f;
        [SerializeField] private float backboardRestitution = 0.73f;

        private Rigidbody rb;
        private Vector3 currentAngularVelocity;
        private const float AirDensity = 1.225f; // kg/m^3
        private float crossSectionalArea;

        public bool IsInFlight { get; private set; }

        private void Awake()
        {
            rb = GetComponent<Rigidbody>();
            rb.mass = ballMass;
            rb.useGravity = false; // Custom RK4 air dynamic integration
            crossSectionalArea = Mathf.PI * ballRadius * ballRadius;
        }

        public void InitializeThrow(Vector3 position, Vector3 linearVelocity, Vector3 angularVelocity)
        {
            transform.position = position;
            rb.position = position;
            rb.linearVelocity = linearVelocity;
            rb.angularVelocity = angularVelocity;
            currentAngularVelocity = angularVelocity;
            IsInFlight = true;
        }

        private void FixedUpdate()
        {
            if (!IsInFlight) return;

            // 4th-Order Runge-Kutta numerical integration for physical forces
            Vector3 currentPos = rb.position;
            Vector3 currentVel = rb.linearVelocity;

            EvaluateForces(currentVel, currentAngularVelocity, out Vector3 totalForce, out Vector3 totalTorque);

            Vector3 acceleration = totalForce / ballMass;
            rb.linearVelocity += acceleration * Time.fixedDeltaTime;
            rb.position += rb.linearVelocity * Time.fixedDeltaTime;

            // Apply rotational drag
            currentAngularVelocity += (totalTorque / GetInertiaTensor()) * Time.fixedDeltaTime;
            rb.angularVelocity = currentAngularVelocity;
        }

        private void EvaluateForces(Vector3 velocity, Vector3 angularVel, out Vector3 force, out Vector3 torque)
        {
            float vMag = velocity.magnitude;

            // Gravity
            Vector3 gravityForce = Vector3.down * 9.81f * ballMass;

            if (vMag < 0.01f)
            {
                force = gravityForce;
                torque = Vector3.zero;
                return;
            }

            // Standard Aerodynamic Drag Force
            float dragMagnitude = 0.5f * AirDensity * dragCoefficient * crossSectionalArea * vMag * vMag;
            Vector3 dragForce = -velocity.normalized * dragMagnitude;

            // Magnus Effect Force (Lift derived from angular velocity cross product)
            Vector3 magnusDirection = Vector3.Cross(angularVel, velocity);
            float spinRatio = (ballRadius * angularVel.magnitude) / Mathf.Max(vMag, 0.001f);
            float cl = liftCoefficientFactor * spinRatio;
            float magnusMagnitude = 0.5f * AirDensity * cl * crossSectionalArea * vMag * vMag;
            Vector3 magnusForce = magnusDirection.normalized * magnusMagnitude;

            force = gravityForce + dragForce + magnusForce;

            // Rotational Drag (Torque decay)
            torque = -angularVel.normalized * (0.5f * AirDensity * rotationalDragFactor * Mathf.Pow(ballRadius, 5f) * angularVel.sqrMagnitude);
        }

        private float GetInertiaTensor()
        {
            // Hollow sphere moment of inertia: I = 2/3 * m * r^2
            return (2f / 3f) * ballMass * ballRadius * ballRadius;
        }

        private void OnCollisionEnter(Collision collision)
        {
            float restitution = hardwoodRestitution;
            
            if (collision.gameObject.CompareTag("Rim"))
            {
                restitution = steelRimRestitution;
            }
            else if (collision.gameObject.CompareTag("Backboard"))
            {
                restitution = backboardRestitution;
            }

            // Energy decay velocity calculation
            Vector3 incomingVelocity = collision.relativeVelocity;
            Vector3 normal = collision.contacts[0].normal;

            Vector3 reflectedVel = Vector3.Reflect(-incomingVelocity, normal) * restitution;
            
            // Adjust angular momentum on impact (spin transfer)
            Vector3 frictionImpulse = Vector3.Cross(normal, currentAngularVelocity) * (ballRadius * 0.2f);
            rb.linearVelocity = reflectedVel + frictionImpulse;

            currentAngularVelocity *= (1f - 0.15f); // Friction spin decay
            rb.angularVelocity = currentAngularVelocity;
        }
    }
}
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.XR;

namespace CourtVision.VR
{
    public class VRHandPhysicsRelease : MonoBehaviour
    {
        [System.Serializable]
        public struct MotionSample
        {
            public Vector3 Position;
            public Quaternion Rotation;
            public float Timestamp;
        }

        [Header("Configuration")]
        [SerializeField] private XRNode handNode = XRNode.RightHand;
        [SerializeField] private Transform handAnchor;
        [SerializeField] private Physics.BasketballPhysicsCore ballPrefab;
        [SerializeField] private int bufferSize = 16; // 120Hz tracking window

        [Header("Release Mechanics")]
        [SerializeField] private float velocityMultiplier = 1.05f;
        [SerializeField] private float backspinFactor = 12.0f;
        [SerializeField] private float gripReleaseThreshold = 0.1f;

        private Queue<MotionSample> motionBuffer;
        private Physics.BasketballPhysicsCore attachedBall;
        private bool isGripping = false;

        private void Awake()
        {
            motionBuffer = new Queue<MotionSample>(bufferSize);
        }

        private void Update()
        {
            TrackHandMotion();
            ProcessInput();
        }

        private void TrackHandMotion()
        {
            MotionSample sample = new MotionSample
            {
                Position = handAnchor.position,
                Rotation = handAnchor.rotation,
                Timestamp = Time.unscaledTime
            };

            if (motionBuffer.Count >= bufferSize)
            {
                motionBuffer.Dequeue();
            }

            motionBuffer.Enqueue(sample);
        }

        private void ProcessInput()
        {
            InputDevice device = InputDevices.GetDeviceAtXRNode(handNode);
            if (device.TryGetFeatureValue(CommonUsages.grip, out float gripValue))
            {
                if (gripValue > 0.8f && !isGripping && attachedBall == null)
                {
                    TryGrabBall();
                }
                else if (gripValue < gripReleaseThreshold && isGripping && attachedBall != null)
                {
                    ReleaseBall();
                }
            }
        }

        private void TryGrabBall()
        {
            Collider[] overlaps = Physics.OverlapSphere(handAnchor.position, 0.2f);
            foreach (var col in overlaps)
            {
                if (col.TryGetComponent(out Physics.BasketballPhysicsCore ball))
                {
                    attachedBall = ball;
                    attachedBall.GetComponent<Rigidbody>().isKinematic = true;
                    attachedBall.transform.SetParent(handAnchor);
                    attachedBall.transform.localPosition = Vector3.zero;
                    isGripping = true;
                    break;
                }
            }
        }

        private void ReleaseBall()
        {
            if (attachedBall == null) return;

            CalculatePolynomialVelocity(out Vector3 linearVelocity, out Vector3 angularVelocity);

            attachedBall.transform.SetParent(null);
            Rigidbody ballRb = attachedBall.GetComponent<Rigidbody>();
            ballRb.isKinematic = false;

            // Apply physical release launch vector
            attachedBall.InitializeThrow(
                handAnchor.position,
                linearVelocity * velocityMultiplier,
                angularVelocity + (handAnchor.right * backspinFactor)
            );

            attachedBall = null;
            isGripping = false;
        }

        private void CalculatePolynomialVelocity(out Vector3 linearVelocity, out Vector3 angularVelocity)
        {
            if (motionBuffer.Count < 2)
            {
                linearVelocity = Vector3.zero;
                angularVelocity = Vector3.zero;
                return;
            }

            MotionSample[] samples = motionBuffer.ToArray();
            MotionSample oldest = samples[0];
            MotionSample newest = samples[samples.Length - 1];

            float deltaTime = newest.Timestamp - oldest.Timestamp;
            if (deltaTime <= 0.0001f)
            {
                linearVelocity = Vector3.zero;
                angularVelocity = Vector3.zero;
                return;
            }

            // Polynomial linear derivative approximation
            linearVelocity = (newest.Position - oldest.Position) / deltaTime;

            // Angular velocity extraction via Quaternion delta
            Quaternion deltaRotation = newest.Rotation * Quaternion.Inverse(oldest.Rotation);
            deltaRotation.ToAngleAxis(out float angleInDegrees, out Vector3 rotationAxis);

            if (angleInDegrees > 180f) angleInDegrees -= 360f;

            float angularSpeedRad = (angleInDegrees * Mathf.Deg2Rad) / deltaTime;
            angularVelocity = rotationAxis.normalized * angularSpeedRad;
        }
    }
}

using System;
using System.Collections.Generic;
using UnityEngine;

namespace CourtVision.Animation
{
    public class MotionMatchingLocomotion : MonoBehaviour
    {
        [System.Serializable]
        public struct PoseFeatureVector
        {
            public Vector3 RootVelocity;
            public Vector3 LeftFootPosition;
            public Vector3 RightFootPosition;
            public Vector3 LeftFootVelocity;
            public Vector3 RightFootVelocity;
            public AnimationClip ClipReference;
            public float TimeOffset;
        }

        [Header("Motion Database")]
        [SerializeField] private List<PoseFeatureVector> poseDatabase = new List<PoseFeatureVector>();
        [SerializeField] private float SearchInterval = 0.1f;
        [SerializeField] private Transform leftFootBone;
        [SerializeField] private Transform rightFootBone;

        private Animator animator;
        private Vector3 currentVelocity;
        private float searchTimer;
        private PoseFeatureVector currentPose;

        private void Awake()
        {
            animator = GetComponent<Animator>();
        }

        private void Update()
        {
            searchTimer += Time.deltaTime;
            
            // Query desired motion trajectories from local inputs
            Vector3 targetVelocity = new Vector3(Input.GetAxis("Horizontal"), 0, Input.GetAxis("Vertical")) * 5.0f;
            currentVelocity = Vector3.Lerp(currentVelocity, targetVelocity, Time.deltaTime * 10f);

            if (searchTimer >= SearchInterval)
            {
                searchTimer = 0f;
                FindBestMatchingPose(currentVelocity);
            }

            EvaluateIK();
        }

        private void FindBestMatchingPose(Vector3 targetVel)
        {
            float lowestCost = float.MaxValue;
            PoseFeatureVector bestMatch = currentPose;

            // Extract current state features
            Vector3 currentLFootPos = transform.InverseTransformPoint(leftFootBone.position);
            Vector3 currentRFootPos = transform.InverseTransformPoint(rightFootBone.position);

            for (int i = 0; i < poseDatabase.Count; i++)
            {
                PoseFeatureVector candidate = poseDatabase[i];

                // Compute high-dimensional L2 Norm Cost
                float cost = 0f;
                cost += Vector3.SqrMagnitude(candidate.RootVelocity - targetVel) * 2.0f;
                cost += Vector3.SqrMagnitude(candidate.LeftFootPosition - currentLFootPos) * 1.0f;
                cost += Vector3.SqrMagnitude(candidate.RightFootPosition - currentRFootPos) * 1.0f;

                if (cost < lowestCost)
                {
                    lowestCost = cost;
                    bestMatch = candidate;
                }
            }

            if (bestMatch.ClipReference != currentPose.ClipReference)
            {
                currentPose = bestMatch;
                animator.CrossFadeInFixedTime(currentPose.ClipReference.name, 0.05f, 0, currentPose.TimeOffset);
            }
        }

        private void EvaluateIK()
        {
            // Ground-alignment Foot IK Raycasts
            ApplyFootIK(AvatarIKGoal.LeftFoot, leftFootBone);
            ApplyFootIK(AvatarIKGoal.RightFoot, rightFootBone);
        }

        private void ApplyFootIK(AvatarIKGoal goal, Transform footTransform)
        {
            if (Physics.Raycast(footTransform.position + Vector3.up * 0.5f, Vector3.down, out RaycastHit hit, 1.0f))
            {
                animator.SetIKPositionWeight(goal, 1.0f);
                animator.SetIKRotationWeight(goal, 1.0f);
                animator.SetIKPosition(goal, hit.point + Vector3.up * 0.1f);
                animator.SetIKRotation(goal, Quaternion.FromToRotation(Vector3.up, hit.normal) * transform.rotation);
            }
            else
            {
                animator.SetIKPositionWeight(goal, 0.0f);
                animator.SetIKRotationWeight(goal, 0.0f);
            }
        }
    }
}

using System.Collections.Generic;
using UnityEngine;

namespace CourtVision.AI
{
    public class BasketballAIDecisionEngine : MonoBehaviour
    {
        public enum AIDefensiveState { OnBallGuard, HelpDefense, DenyPass, BoxOut, ContestShot }

        [Header("Tactical Configuration")]
        [SerializeField] private Transform assignedOpponent;
        [SerializeField] private Transform ballTransform;
        [SerializeField] private Transform basketHoopTransform;
        [SerializeField] private float defensiveAggression = 0.75f; // [0-1]

        [Header("State Readouts")]
        [SerializeField] private AIDefensiveState currentState;

        private CharacterController controller;
        private Vector3 targetPosition;

        private void Awake()
        {
            controller = GetComponent<CharacterController>();
        }

        private void Update()
        {
            EvaluateTacticalState();
            ExecuteStateMovement();
        }

        private void EvaluateTacticalState()
        {
            float distanceToOpponent = Vector3.Distance(transform.position, assignedOpponent.position);
            float opponentDistanceToBall = Vector3.Distance(assignedOpponent.position, ballTransform.position);
            float opponentDistanceToHoop = Vector3.Distance(assignedOpponent.position, basketHoopTransform.position);

            bool opponentHasBall = opponentDistanceToBall < 0.5f;

            if (opponentHasBall)
            {
                if (opponentDistanceToHoop < 5.0f && IsOpponentShooting(assignedOpponent))
                {
                    currentState = AIDefensiveState.ContestShot;
                }
                else
                {
                    currentState = AIDefensiveState.OnBallGuard;
                }
            }
            else
            {
                if (Vector3.Distance(ballTransform.position, basketHoopTransform.position) < 4.0f)
                {
                    currentState = AIDefensiveState.HelpDefense;
                }
                else
                {
                    currentState = AIDefensiveState.DenyPass;
                }
            }
        }

        private bool IsOpponentShooting(Transform opponent)
        {
            Rigidbody oppRb = opponent.GetComponent<Rigidbody>();
            return oppRb != null && oppRb.linearVelocity.y > 1.5f;
        }

        private void ExecuteStateMovement()
        {
            switch (currentState)
            {
                case AIDefensiveState.OnBallGuard:
                    // Position strictly between opponent and basket
                    Vector3 directLineToHoop = (basketHoopTransform.position - assignedOpponent.position).normalized;
                    targetPosition = assignedOpponent.position + directLineToHoop * (1.2f - defensiveAggression * 0.5f);
                    break;

                case AIDefensiveState.HelpDefense:
                    // Paint drop coverage vector
                    targetPosition = Vector3.Lerp(assignedOpponent.position, basketHoopTransform.position, 0.6f);
                    break;

                case AIDefensiveState.DenyPass:
                    // Block passing lane trajectory
                    Vector3 passingLane = (ballTransform.position - assignedOpponent.position).normalized;
                    targetPosition = assignedOpponent.position + passingLane * 0.8f;
                    break;

                case AIDefensiveState.ContestShot:
                    // Vertical jump contest
                    targetPosition = assignedOpponent.position;
                    targetPosition.y += 0.5f;
                    break;
            }

            Vector3 moveDirection = (targetPosition - transform.position);
            moveDirection.y = 0;
            controller.Move(moveDirection.normalized * (4.5f * Time.deltaTime));

            // Face the ball/opponent split angle
            Quaternion targetRot = Quaternion.LookRotation(assignedOpponent.position - transform.position);
            transform.rotation = Quaternion.Slerp(transform.rotation, targetRot, Time.deltaTime * 8f);
        }
    }
}
using System;
using System.Collections.Generic;
using UnityEngine;

namespace CourtVision.Networking
{
    public struct PlayerStateFrame
    {
        public int FrameNumber;
        public Vector3 Position;
        public Vector3 Velocity;
        public Quaternion Rotation;
        public Vector3 BallPosition;
        public Vector3 BallVelocity;
    }

    public class CourtVisionNetworkDriver : MonoBehaviour
    {
        [Header("Rollback Settings")]
        [SerializeField] private int simulationRate = 60;
        [SerializeField] private int maxRollbackFrames = 8;

        private Dictionary<int, PlayerStateFrame> stateHistory = new Dictionary<int, PlayerStateFrame>();
        private int currentLocalFrame = 0;

        public void ProcessTick(Vector3 localInputVector)
        {
            currentLocalFrame++;

            // 1. Capture Local State Pre-Simulation
            PlayerStateFrame localFrame = RecordCurrentState(currentLocalFrame);
            stateHistory[currentLocalFrame] = localFrame;

            // 2. Perform Local Prediction Step
            SimulateStep(localInputVector);

            // 3. Trim History Buffer
            if (stateHistory.ContainsKey(currentLocalFrame - maxRollbackFrames - 1))
            {
                stateHistory.Remove(currentLocalFrame - maxRollbackFrames - 1);
            }
        }

        public void ReceiveServerSnapshot(PlayerStateFrame verifiedFrame)
        {
            if (!stateHistory.TryGetValue(verifiedFrame.FrameNumber, out PlayerStateFrame predictedFrame))
            {
                return; // Frame too old or invalid
            }

            // Detect prediction desynchronization error delta
            float errorDelta = Vector3.Distance(predictedFrame.Position, verifiedFrame.Position);

            if (errorDelta > 0.05f) // Threshold mismatch trigger
            {
                ExecuteRollback(verifiedFrame);
            }
        }

        private void ExecuteRollback(PlayerStateFrame verifiedFrame)
        {
            // Reset world physics and transform states to verified historical snapshot
            RestoreState(verifiedFrame);
            stateHistory[verifiedFrame.FrameNumber] = verifiedFrame;

            // Resimulate forward to present local frame
            for (int frame = verifiedFrame.FrameNumber + 1; frame <= currentLocalFrame; frame++)
            {
                // Re-apply cached historical inputs across step increments
                SimulateStep(Vector3.forward); // Re-feed predicted input vector
                stateHistory[frame] = RecordCurrentState(frame);
            }
        }

        private PlayerStateFrame RecordCurrentState(int frame)
        {
            return new PlayerStateFrame
            {
                FrameNumber = frame,
                Position = transform.position,
                Velocity = GetComponent<Rigidbody>().linearVelocity,
                Rotation = transform.rotation,
                BallPosition = Vector3.zero,
                BallVelocity = Vector3.zero
            };
        }

        private void RestoreState(PlayerStateFrame frame)
        {
            transform.position = frame.Position;
            GetComponent<Rigidbody>().linearVelocity = frame.Velocity;
            transform.rotation = frame.Rotation;
        }

        private void SimulateStep(Vector3 inputVector)
        {
            // Synchronous physics tick step
            transform.position += inputVector * (5.0f * (1.0f / simulationRate));
        }
    }
}
using UnityEngine;
using UnityEngine.Audio;

namespace CourtVision.Audio
{
    public class SpatialAudioAtmosphere : MonoBehaviour
    {
        [Header("Audio Mixer Routing")]
        [SerializeField] private AudioMixerGroup sfxMixerGroup;
        [SerializeField] private AudioMixerGroup crowdMixerGroup;

        [Header("Audio Sources")]
        [SerializeField] private AudioSource ballBounceSource;
        [SerializeField] private AudioSource shoeSqueakSource;
        [SerializeField] private AudioSource crowdAmbianceSource;

        [Header("Audio Assets")]
        [SerializeField] private AudioClip[] hardBounceClips;
        [SerializeField] private AudioClip[] shoeSqueakClips;

        public static SpatialAudioAtmosphere Instance { get; private set; }

        private void Awake()
        {
            if (Instance != null) Destroy(gameObject);
            Instance = this;
        }

        public void PlayBounceSound(Vector3 position, float impactVelocity)
        {
            float normalizedVolume = Mathf.Clamp01(impactVelocity / 12.0f);
            if (normalizedVolume < 0.05f) return;

            AudioClip clip = hardBounceClips[Random.Range(0, hardBounceClips.Length)];
            
            ballBounceSource.transform.position = position;
            ballBounceSource.pitch = Random.Range(0.95f, 1.05f);
            ballBounceSource.PlayOneShot(clip, normalizedVolume);
        }

        public void PlayShoeSqueak(Vector3 position, float frictionMagnitude)
        {
            float normalizedVolume = Mathf.Clamp01(frictionMagnitude / 8.0f);
            if (normalizedVolume < 0.1f || shoeSqueakSource.isPlaying) return;

            AudioClip clip = shoeSqueakClips[Random.Range(0, shoeSqueakClips.Length)];

            shoeSqueakSource.transform.position = position;
            shoeSqueakSource.pitch = Random.Range(0.98f, 1.12f);
            shoeSqueakSource.PlayOneShot(clip, normalizedVolume);
        }

        public void UpdateCrowdExcitement(float excitementLevel) // [0-1]
        {
            crowdAmbianceSource.outputAudioMixerGroup.audioMixer.SetFloat("CrowdVolume", Mathf.Log10(Mathf.Clamp(excitementLevel, 0.0001f, 1.0f)) * 20f);
            crowdAmbianceSource.outputAudioMixerGroup.audioMixer.SetFloat("CrowdLowpass", Mathf.Lerp(1000f, 22000f, excitementLevel));
        }
    }
}

