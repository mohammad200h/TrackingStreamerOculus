using System;
using System.Collections.Generic;
using System.Net;
using System.Net.Sockets;
using System.Text;
using UnityEngine;

/// <summary>
/// Streams hand/head tracking over UDP in the same logical layout as avp_stream VisionProTeleop
/// (4x4 matrices, 27-joint skeleton, pinch distance, wrist roll, Y-up to Z-up).
/// </summary>
public class VisionProFormatTracking : MonoBehaviour
{
    public const int JointCount = 27;
    public const int FingerCompatCount = 25;

    [Header("UDP")]
    [Tooltip("When enabled, PC sends a subscribe packet to subscribePort; Quest streams to the PC address from that packet. No PC IP in Unity.")]
    public bool useSubscribeMode = true;
    [Tooltip("Quest listens here for subscribe packets from Python (matches quest_subscribe_port).")]
    public int subscribePort = 5007;
    [Tooltip("Port on the subscriber (PC) where tracking JSON is sent.")]
    public int streamPort = 5006;
    [Tooltip("Legacy fixed destination when useSubscribeMode is false.")]
    public string host = "127.0.0.1";
    public int port = 5006;

    [Header("Tracking sources")]
    public OVRSkeleton leftSkeleton;
    public OVRSkeleton rightSkeleton;
    public Transform headTransform;

    [Header("Options")]
    public bool applyYUpToZUp = true;
    public bool flipX;
    public bool applyHeadRotationFix = true;
    public bool drawDebug;

    static readonly Matrix4x4 Yup2Zup = new Matrix4x4(
        new Vector4(1f, 0f, 0f, 0f),
        new Vector4(0f, 0f, 1f, 0f),
        new Vector4(0f, -1f, 0f, 0f),
        new Vector4(0f, 0f, 0f, 1f));

    static readonly Matrix4x4 FlipXMatrix = Matrix4x4.Scale(new Vector3(-1f, 1f, 1f));
    static readonly Matrix4x4 HeadFixRotXNeg90 = Matrix4x4.Rotate(Quaternion.Euler(-90f, 0f, 0f));

    UdpClient _udp;
    UdpClient _listenUdp;
    IPEndPoint _remote;
    readonly Mat4Flat[] _leftArmScratch = new Mat4Flat[JointCount];
    readonly Mat4Flat[] _rightArmScratch = new Mat4Flat[JointCount];

    void Awake()
    {
        for (int i = 0; i < JointCount; i++)
        {
            _leftArmScratch[i] = Mat4Flat.Identity();
            _rightArmScratch[i] = Mat4Flat.Identity();
        }
    }

    void Start()
    {
        _udp = new UdpClient();
        if (useSubscribeMode)
        {
            _listenUdp = new UdpClient(subscribePort);
            _remote = null;
            if (drawDebug)
                Debug.Log($"VisionProFormatTracking: subscribe mode, listening on UDP {subscribePort}, streaming to subscriber port {streamPort}");
        }
        else
        {
            _remote = new IPEndPoint(IPAddress.Parse(host), port);
            if (drawDebug)
                Debug.Log($"VisionProFormatTracking: fixed host {host}:{port}");
        }

        if (headTransform == null)
        {
            var cam = Camera.main;
            if (cam != null)
                headTransform = cam.transform;
        }
    }

    void OnDestroy()
    {
        _listenUdp?.Close();
        _listenUdp?.Dispose();
        _udp?.Close();
        _udp?.Dispose();
    }

    void Update()
    {
        if (useSubscribeMode)
            PollSubscribe();
        if (_remote == null)
            return;
        Publish(BuildPacket());
    }

    void PollSubscribe()
    {
        if (_listenUdp == null)
            return;
        try
        {
            while (_listenUdp.Available > 0)
            {
                IPEndPoint from = new IPEndPoint(IPAddress.Any, 0);
                var data = _listenUdp.Receive(ref from);
                if (data == null || data.Length == 0)
                    continue;
                _remote = new IPEndPoint(from.Address, streamPort);
                if (drawDebug)
                    Debug.Log($"VisionProFormatTracking: subscriber {from.Address} -> stream port {streamPort}");
            }
        }
        catch (Exception e)
        {
            if (drawDebug)
                Debug.LogWarning($"VisionProFormatTracking subscribe recv failed: {e.Message}");
        }
    }

    VisionProTrackingUdpPacket BuildPacket()
    {
        ProcessHand(leftSkeleton, _leftArmScratch, out var leftWrist, out var leftPinch);
        ProcessHand(rightSkeleton, _rightArmScratch, out var rightWrist, out var rightPinch);

        var head = BuildHeadMatrix();

        return new VisionProTrackingUdpPacket
        {
            format_version = "avp_tracking_v1",
            head = head,
            left_wrist = leftWrist,
            right_wrist = rightWrist,
            left_arm = new Mat4Array { items = _leftArmScratch },
            right_arm = new Mat4Array { items = _rightArmScratch },
            left_fingers = SliceFingers(_leftArmScratch),
            right_fingers = SliceFingers(_rightArmScratch),
            left_pinch_distance = leftPinch,
            right_pinch_distance = rightPinch,
            left_wrist_roll = GetWristRoll(leftWrist),
            right_wrist_roll = GetWristRoll(rightWrist),
        };
    }

    Mat4Flat BuildHeadMatrix()
    {
        if (headTransform == null)
            return Mat4Flat.Identity();

        var world = TransformForOutput(headTransform.localToWorldMatrix, wristLocal: false);
        if (applyHeadRotationFix)
            world = world * HeadFixRotXNeg90;

        return Mat4Flat.FromMatrix(world);
    }

    Matrix4x4 TransformForOutput(Matrix4x4 matrix, bool wristLocal)
    {
        if (applyYUpToZUp)
            matrix = wristLocal ? Yup2Zup * matrix * Yup2Zup.inverse : Yup2Zup * matrix;
        if (flipX)
            matrix = FlipXMatrix * matrix * FlipXMatrix;
        return matrix;
    }

    static Mat4Array SliceFingers(Mat4Flat[] arm)
    {
        var fingers = new Mat4Flat[FingerCompatCount];
        Array.Copy(arm, fingers, FingerCompatCount);
        return new Mat4Array { items = fingers };
    }

    void ProcessHand(OVRSkeleton skeleton, Mat4Flat[] armOut, out Mat4Flat wristOut, out float pinchOut)
    {
        wristOut = Mat4Flat.Identity();
        pinchOut = 0f;
        for (int i = 0; i < JointCount; i++)
            armOut[i] = Mat4Flat.Identity();

        if (skeleton == null || !skeleton.IsDataValid || !skeleton.IsDataHighConfidence)
            return;

        var boneTransforms = new Dictionary<OVRSkeleton.BoneId, Transform>();
        foreach (var bone in skeleton.Bones)
            boneTransforms[bone.Id] = bone.Transform;

        if (!boneTransforms.TryGetValue(OVRSkeleton.BoneId.Hand_WristRoot, out var wristT))
            return;

        var wristWorld = wristT.localToWorldMatrix;
        wristOut = Mat4Flat.FromMatrix(TransformForOutput(wristWorld, wristLocal: false));

        var wristInv = wristWorld.inverse;

        for (int i = 0; i < JointCount; i++)
        {
            if (!TryGetBoneForJointIndex(i, boneTransforms, out var jointT))
                continue;

            var local = wristInv * jointT.localToWorldMatrix;
            armOut[i] = Mat4Flat.FromMatrix(TransformForOutput(local, wristLocal: true));
        }

        pinchOut = Vector3.Distance(
            GetTranslation(armOut[4]),
            GetTranslation(armOut[9]));
    }

    static Vector3 GetTranslation(Mat4Flat m)
    {
        return new Vector3(m.m[3], m.m[7], m.m[11]);
    }

    static bool TryGetBoneForJointIndex(
        int jointIndex,
        Dictionary<OVRSkeleton.BoneId, Transform> bones,
        out Transform transform)
    {
        transform = null;
        if (!bones.TryGetValue(MapJointIndexToBoneId(jointIndex), out transform))
            return false;
        return transform != null;
    }

    /// <summary>Vision Pro 27-joint order (avp_stream JOINT_NAMES).</summary>
    static OVRSkeleton.BoneId MapJointIndexToBoneId(int index)
    {
        switch (index)
        {
            case 0: return OVRSkeleton.BoneId.Hand_WristRoot;
            case 1: return OVRSkeleton.BoneId.Hand_Thumb0;
            case 2: return OVRSkeleton.BoneId.Hand_Thumb1;
            case 3: return OVRSkeleton.BoneId.Hand_Thumb3;
            case 4: return OVRSkeleton.BoneId.Hand_ThumbTip;
            case 5: return OVRSkeleton.BoneId.Hand_Index1;
            case 6: return OVRSkeleton.BoneId.Hand_Index1;
            case 7: return OVRSkeleton.BoneId.Hand_Index2;
            case 8: return OVRSkeleton.BoneId.Hand_Index3;
            case 9: return OVRSkeleton.BoneId.Hand_IndexTip;
            case 10: return OVRSkeleton.BoneId.Hand_Middle1;
            case 11: return OVRSkeleton.BoneId.Hand_Middle1;
            case 12: return OVRSkeleton.BoneId.Hand_Middle2;
            case 13: return OVRSkeleton.BoneId.Hand_Middle3;
            case 14: return OVRSkeleton.BoneId.Hand_MiddleTip;
            case 15: return OVRSkeleton.BoneId.Hand_Ring1;
            case 16: return OVRSkeleton.BoneId.Hand_Ring1;
            case 17: return OVRSkeleton.BoneId.Hand_Ring2;
            case 18: return OVRSkeleton.BoneId.Hand_Ring3;
            case 19: return OVRSkeleton.BoneId.Hand_RingTip;
            case 20: return OVRSkeleton.BoneId.Hand_Pinky0;
            case 21: return OVRSkeleton.BoneId.Hand_Pinky1;
            case 22: return OVRSkeleton.BoneId.Hand_Pinky2;
            case 23: return OVRSkeleton.BoneId.Hand_Pinky3;
            case 24: return OVRSkeleton.BoneId.Hand_PinkyTip;
            case 25: return OVRSkeleton.BoneId.Hand_ForearmStub;
            case 26: return OVRSkeleton.BoneId.Hand_ForearmStub;
            default: return OVRSkeleton.BoneId.Invalid;
        }
    }

    /// <summary>Matches avp_stream get_wrist_roll (rotation about wrist x after z/y alignment).</summary>
    static float GetWristRoll(Mat4Flat wrist)
    {
        float r00 = wrist.m[0], r10 = wrist.m[4], r20 = wrist.m[8];
        float r02 = wrist.m[2], r12 = wrist.m[6], r22 = wrist.m[10];
        float r11 = wrist.m[5], r21 = wrist.m[9];

        float thetaZ = Mathf.Atan2(r10, r00);
        float cz = Mathf.Cos(-thetaZ);
        float sz = Mathf.Sin(-thetaZ);

        float r00z = cz * r00 - sz * r10;
        float r02z = cz * r02 - sz * r12;

        float thetaY = Mathf.Atan2(r02z, r00z);
        float cy = Mathf.Cos(-thetaY);
        float sy = Mathf.Sin(-thetaY);

        float r11y = r11;
        float r21y = cy * r21 - sy * r22;

        return Mathf.Atan2(r21y, r11y);
    }

    void Publish(VisionProTrackingUdpPacket packet)
    {
        var json = JsonUtility.ToJson(packet);
        var bytes = Encoding.UTF8.GetBytes(json);
        try
        {
            _udp.Send(bytes, bytes.Length, _remote);
        }
        catch (Exception e)
        {
            if (drawDebug)
                Debug.LogWarning($"VisionProFormatTracking UDP send failed: {e.Message}");
        }
    }
}

[Serializable]
public class Mat4Flat
{
    public float[] m = new float[16];

    public static Mat4Flat Identity()
    {
        var result = new Mat4Flat();
        result.m[0] = result.m[5] = result.m[10] = result.m[15] = 1f;
        return result;
    }

    public static Mat4Flat FromMatrix(Matrix4x4 matrix)
    {
        var result = new Mat4Flat();
        for (int row = 0; row < 4; row++)
        {
            for (int col = 0; col < 4; col++)
                result.m[row * 4 + col] = matrix[row, col];
        }
        return result;
    }
}

[Serializable]
public class Mat4Array
{
    public Mat4Flat[] items;
}

[Serializable]
public class VisionProTrackingUdpPacket
{
    public string format_version;
    public Mat4Flat head;
    public Mat4Flat left_wrist;
    public Mat4Flat right_wrist;
    public Mat4Array left_arm;
    public Mat4Array right_arm;
    public Mat4Array left_fingers;
    public Mat4Array right_fingers;
    public float left_pinch_distance;
    public float right_pinch_distance;
    public float left_wrist_roll;
    public float right_wrist_roll;
}
