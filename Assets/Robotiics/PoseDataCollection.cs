using UnityEngine;
using OculusSampleFramework;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.UnityRoboticsDemo;
using RosMessageTypes.HandInterface;


public class HandLandmarkTracker : MonoBehaviour
{
    ROSConnection ros;
    public string topicName = "hands_pose";
    // Publish the cube's position and rotation every N seconds
    public float publishMessageFrequency = 0.001f;

    // Used to determine how much time has elapsed since the last message was published
    private float timeElapsed;

    public OVRSkeleton left_skeleton;
    public OVRSkeleton right_skeleton;

    private HandMsg left_hand;
    private HandMsg right_hand;

    public bool drawDebug = true;

    void Start()
    {
        // start the ROS connection
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<HandsMsg>(topicName);
    }

    void Update()
    {
        timeElapsed += Time.deltaTime;
        if (timeElapsed > publishMessageFrequency)
        {
   

            left_hand = ProcessHand(left_skeleton,false,true);
            right_hand = ProcessHand(right_skeleton);

            HandsMsg hands = new HandsMsg(left_hand, right_hand);

            // Finally send the message to server_endpoint.py running in ROS
            ros.Publish(topicName, hands);
            timeElapsed = 0;
            // Debug.Log("publishing");
       
        }
    }

    HandMsg ProcessHand(OVRSkeleton skeleton, bool logging = false, bool left = false)
    {
        HandMsg hand = new HandMsg();
        Transform wristTransform = null;
        Vector3 indexLocal = Vector3.zero;

        if (skeleton != null && skeleton.IsDataValid && skeleton.IsDataHighConfidence)
        {
            foreach (var bone in skeleton.Bones)
            {
                OVRSkeleton.BoneId boneId = bone.Id;
                Transform boneTransform = bone.Transform;

                if (boneId == OVRSkeleton.BoneId.Hand_WristRoot)
                {
                    wristTransform = boneTransform;
                    hand.palm.position.x = boneTransform.position.x;
                    hand.palm.position.y = boneTransform.position.y;
                    hand.palm.position.z = boneTransform.position.z;
                    hand.palm.orientation.x = boneTransform.rotation.x;
                    hand.palm.orientation.y = boneTransform.rotation.y;
                    hand.palm.orientation.z = boneTransform.rotation.z;
                    hand.palm.orientation.w = boneTransform.rotation.w;
                }
                else
                {
                    switch (boneId)
                    { 
                        case OVRSkeleton.BoneId.Hand_IndexTip:
                            indexLocal = wristTransform.InverseTransformPoint(boneTransform.position);
                            hand.index_tip.position.x = indexLocal.x;
                            hand.index_tip.position.y = indexLocal.y;
                            hand.index_tip.position.z = indexLocal.z;
                            Debug.Log($" index:: x y z {hand.index_tip.position.x} {hand.index_tip.position.y} {hand.index_tip.position.z}");

                            break;
                        case OVRSkeleton.BoneId.Hand_MiddleTip:
                            indexLocal = wristTransform.InverseTransformPoint(boneTransform.position);
                            hand.middle_tip.position.x = indexLocal.x;
                            hand.middle_tip.position.y = indexLocal.y;
                            hand.middle_tip.position.z = indexLocal.z;
                            break;
                        case OVRSkeleton.BoneId.Hand_RingTip:
                            indexLocal = wristTransform.InverseTransformPoint(boneTransform.position);
                            hand.ring_tip.position.x = indexLocal.x;
                            hand.ring_tip.position.y = indexLocal.y;
                            hand.ring_tip.position.z = indexLocal.z;
                            break;
                        case OVRSkeleton.BoneId.Hand_PinkyTip:
                            indexLocal = wristTransform.InverseTransformPoint(boneTransform.position);
                            hand.pinky_tip.position.x = indexLocal.x;
                            hand.pinky_tip.position.y = indexLocal.y;
                            hand.pinky_tip.position.z = indexLocal.z;
                            break;
                        case OVRSkeleton.BoneId.Hand_ThumbTip:
                            indexLocal = wristTransform.InverseTransformPoint(boneTransform.position);
                            hand.thumb_tip.position.x = indexLocal.x;
                            hand.thumb_tip.position.y = indexLocal.y;
                            hand.thumb_tip.position.z = indexLocal.z;
                            break;
                    }

                    if(left){
                        switch (boneId){
                            case OVRSkeleton.BoneId.Body_LeftHandThumbDistal:
                                indexLocal = wristTransform.InverseTransformPoint(boneTransform.position);
                                hand.thumb_middle.position.x = indexLocal.x;
                                hand.thumb_middle.position.y = indexLocal.y;
                                hand.thumb_middle.position.z = indexLocal.z;
                                break;
                            case OVRSkeleton.BoneId.Body_LeftHandIndexDistal:
                                indexLocal = wristTransform.InverseTransformPoint(boneTransform.position);
                                hand.index_middle.position.x = indexLocal.x;
                                hand.index_middle.position.y = indexLocal.y;
                                hand.index_middle.position.z = indexLocal.z;
                                break;
                            case OVRSkeleton.BoneId.Body_LeftHandMiddleDistal:
                                indexLocal = wristTransform.InverseTransformPoint(boneTransform.position);
                                hand.middle_middle.position.x = indexLocal.x;
                                hand.middle_middle.position.y = indexLocal.y;
                                hand.middle_middle.position.z = indexLocal.z;
                                break;
                            case OVRSkeleton.BoneId.Body_LeftHandRingDistal:
                                indexLocal = wristTransform.InverseTransformPoint(boneTransform.position);
                                hand.ring_middle.position.x = indexLocal.x;
                                hand.ring_middle.position.y = indexLocal.y;
                                hand.ring_middle.position.z = indexLocal.z;
                                break;
                        }
                    }else{ //Right
                        switch (boneId){
                            case OVRSkeleton.BoneId.Body_RightHandThumbDistal:
                                indexLocal = wristTransform.InverseTransformPoint(boneTransform.position);
                                hand.thumb_middle.position.x = indexLocal.x;
                                hand.thumb_middle.position.y = indexLocal.y;
                                hand.thumb_middle.position.z = indexLocal.z;
                                break;
                            case OVRSkeleton.BoneId.Body_RightHandIndexDistal:
                                indexLocal = wristTransform.InverseTransformPoint(boneTransform.position);
                                hand.index_middle.position.x = indexLocal.x;
                                hand.index_middle.position.y = indexLocal.y;
                                hand.index_middle.position.z = indexLocal.z;
                                break;
                            case OVRSkeleton.BoneId.Body_RightHandMiddleDistal:
                                indexLocal = wristTransform.InverseTransformPoint(boneTransform.position);
                                hand.middle_middle.position.x = indexLocal.x;
                                hand.middle_middle.position.y = indexLocal.y;
                                hand.middle_middle.position.z = indexLocal.z;
                                break;
                            case OVRSkeleton.BoneId.Body_RightHandRingDistal:
                                indexLocal = wristTransform.InverseTransformPoint(boneTransform.position);
                                hand.ring_middle.position.x = indexLocal.x;
                                hand.ring_middle.position.y = indexLocal.y;
                                hand.ring_middle.position.z = indexLocal.z;
                                break;
                        } 
                    }

                 
                }
            }
        }

        return hand;
    }
}
