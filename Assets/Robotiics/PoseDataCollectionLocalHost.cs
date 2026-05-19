using System;
using System.Net;
using System.Net.Sockets;
using System.Text;
using UnityEngine;

[Serializable]
public struct Vector3Data
{
    public float x;
    public float y;
    public float z;

    public static Vector3Data FromVector3(Vector3 v) => new Vector3Data { x = v.x, y = v.y, z = v.z };
}

[Serializable]
public struct QuaternionData
{
    public float x;
    public float y;
    public float z;
    public float w;

    public static QuaternionData FromQuaternion(Quaternion q) =>
        new QuaternionData { x = q.x, y = q.y, z = q.z, w = q.w };
}

[Serializable]
public struct PoseData
{
    public Vector3Data position;
    public QuaternionData orientation;

    public static PoseData FromWorldTransform(Transform t) => new PoseData
    {
        position = Vector3Data.FromVector3(t.position),
        orientation = QuaternionData.FromQuaternion(t.rotation)
    };

    public static PoseData FromLocalPosition(Vector3 localPos) => new PoseData
    {
        position = Vector3Data.FromVector3(localPos),
        orientation = new QuaternionData { x = 0f, y = 0f, z = 0f, w = 1f }
    };
}

[Serializable]
public class HandPoseData
{
    public PoseData pinky_middle;
    public PoseData pinky_tip;
    public PoseData thumb_middle;
    public PoseData thumb_tip;
    public PoseData index_middle;
    public PoseData index_tip;
    public PoseData ring_middle;
    public PoseData ring_tip;
    public PoseData middle_middle;
    public PoseData middle_tip;
    public PoseData palm;
}

[Serializable]
public class HandsPoseData
{
    public string topic = "hands_pose";
    public HandPoseData left;
    public HandPoseData right;
}

public class PoseDataCollectionLocalHost : MonoBehaviour
{
    [Header("Localhost UDP")]
    public string host = "127.0.0.1";
    public int port = 5005;
    public string topicName = "hands_pose";

    public float publishMessageFrequency = 0.001f;

    private float timeElapsed;
    private UdpClient udpClient;
    private IPEndPoint remoteEndPoint;

    public OVRSkeleton left_skeleton;
    public OVRSkeleton right_skeleton;

    public bool drawDebug = true;

    void Start()
    {
        udpClient = new UdpClient();
        remoteEndPoint = new IPEndPoint(IPAddress.Parse(host), port);
    }

    void OnDestroy()
    {
        udpClient?.Close();
        udpClient?.Dispose();
    }

    void Update()
    {
        timeElapsed += Time.deltaTime;
        if (timeElapsed <= publishMessageFrequency)
            return;

        var hands = new HandsPoseData
        {
            topic = topicName,
            left = ProcessHand(left_skeleton, false, true),
            right = ProcessHand(right_skeleton)
        };

        PublishHands(hands);
        timeElapsed = 0;
    }

    void PublishHands(HandsPoseData hands)
    {
        byte[] bytes = Encoding.UTF8.GetBytes(JsonUtility.ToJson(hands));
        try
        {
            udpClient.Send(bytes, bytes.Length, remoteEndPoint);
        }
        catch (Exception e)
        {
            if (drawDebug)
                Debug.LogWarning($"Failed to send hand pose data to {host}:{port}: {e.Message}");
        }
    }

    static void SetLocalTip(ref HandPoseData hand, ref PoseData field, Transform wrist, Transform bone)
    {
        field = PoseData.FromLocalPosition(wrist.InverseTransformPoint(bone.position));
    }

    HandPoseData ProcessHand(OVRSkeleton skeleton, bool logging = false, bool left = false)
    {
        var hand = new HandPoseData();
        Transform wristTransform = null;

        if (skeleton == null || !skeleton.IsDataValid || !skeleton.IsDataHighConfidence)
            return hand;

        foreach (var bone in skeleton.Bones)
        {
            OVRSkeleton.BoneId boneId = bone.Id;
            Transform boneTransform = bone.Transform;

            if (boneId == OVRSkeleton.BoneId.Hand_WristRoot)
            {
                wristTransform = boneTransform;
                hand.palm = PoseData.FromWorldTransform(boneTransform);
            }
            else if (wristTransform != null)
            {
                switch (boneId)
                {
                    case OVRSkeleton.BoneId.Hand_IndexTip:
                        SetLocalTip(ref hand, ref hand.index_tip, wristTransform, boneTransform);
                        if (drawDebug && logging)
                            Debug.Log($" index:: x y z {hand.index_tip.position.x} {hand.index_tip.position.y} {hand.index_tip.position.z}");
                        break;
                    case OVRSkeleton.BoneId.Hand_MiddleTip:
                        SetLocalTip(ref hand, ref hand.middle_tip, wristTransform, boneTransform);
                        break;
                    case OVRSkeleton.BoneId.Hand_RingTip:
                        SetLocalTip(ref hand, ref hand.ring_tip, wristTransform, boneTransform);
                        break;
                    case OVRSkeleton.BoneId.Hand_PinkyTip:
                        SetLocalTip(ref hand, ref hand.pinky_tip, wristTransform, boneTransform);
                        break;
                    case OVRSkeleton.BoneId.Hand_ThumbTip:
                        SetLocalTip(ref hand, ref hand.thumb_tip, wristTransform, boneTransform);
                        break;
                }

                if (left)
                {
                    switch (boneId)
                    {
                        case OVRSkeleton.BoneId.Body_LeftHandThumbDistal:
                            SetLocalTip(ref hand, ref hand.thumb_middle, wristTransform, boneTransform);
                            break;
                        case OVRSkeleton.BoneId.Body_LeftHandIndexDistal:
                            SetLocalTip(ref hand, ref hand.index_middle, wristTransform, boneTransform);
                            break;
                        case OVRSkeleton.BoneId.Body_LeftHandMiddleDistal:
                            SetLocalTip(ref hand, ref hand.middle_middle, wristTransform, boneTransform);
                            break;
                        case OVRSkeleton.BoneId.Body_LeftHandRingDistal:
                            SetLocalTip(ref hand, ref hand.ring_middle, wristTransform, boneTransform);
                            break;
                    }
                }
                else
                {
                    switch (boneId)
                    {
                        case OVRSkeleton.BoneId.Body_RightHandThumbDistal:
                            SetLocalTip(ref hand, ref hand.thumb_middle, wristTransform, boneTransform);
                            break;
                        case OVRSkeleton.BoneId.Body_RightHandIndexDistal:
                            SetLocalTip(ref hand, ref hand.index_middle, wristTransform, boneTransform);
                            break;
                        case OVRSkeleton.BoneId.Body_RightHandMiddleDistal:
                            SetLocalTip(ref hand, ref hand.middle_middle, wristTransform, boneTransform);
                            break;
                        case OVRSkeleton.BoneId.Body_RightHandRingDistal:
                            SetLocalTip(ref hand, ref hand.ring_middle, wristTransform, boneTransform);
                            break;
                    }
                }
            }
        }

        return hand;
    }
}
