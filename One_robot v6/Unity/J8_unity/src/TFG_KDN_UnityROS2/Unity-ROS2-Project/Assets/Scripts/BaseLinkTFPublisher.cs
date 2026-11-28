using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;

using RosMessageTypes.Tf2;               // tf2_msgs/TFMessage
using RosMessageTypes.Geometry;          // geometry_msgs/Transform, Vector3, Quaternion
using RosMessageTypes.Std;               // std_msgs/Header   <-- ¡IMPORTANTE!
using RosMessageTypes.BuiltinInterfaces; // builtin_interfaces/Time

[DisallowMultipleComponent]
public class BaseLinkTFPublisher : MonoBehaviour
{
    public string parentFrame = "odom";
    public string childFrame  = "base_link";
    public float publishRate  = 30f; // Hz
    public Transform poseSource;
    public VelodyneVLP16RealisticPublisher velodyneSource;

    ROSConnection ros;
    float tAccum;

    void Awake()
    {
        if (poseSource == null)
        {
            var recovery = GetComponent<AutoRecoveryURDF>();
            if (recovery != null)
            {
                poseSource = recovery.GetPoseTransform();
            }
        }

        if (poseSource == null)
        {
            poseSource = transform;
        }
    }

    void Start()
    {
        if (velodyneSource != null &&
            (!velodyneSource.isActiveAndEnabled || !velodyneSource.publishInRosFrame ||
             string.IsNullOrWhiteSpace(velodyneSource.frameId) ||
             velodyneSource.frameId == childFrame || velodyneSource.frameId == parentFrame))
        {
            Debug.LogError("BaseLinkTFPublisher: the assigned Velodyne must be active, publish FLU points, and have a distinct frame ID.", this);
            enabled = false;
            return;
        }
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<TFMessageMsg>("/tf");
    }

    void Update()
    {
        tAccum += Time.deltaTime;
        if (tAccum >= 1f / publishRate)
        {
            tAccum = 0f;
            PublishTF();
        }
    }

    void PublishTF()
    {
        ros.Publish("/tf", BuildTransforms(NowRosTime()));
    }

    public TFMessageMsg BuildTransforms(TimeMsg stamp)
    {
        Transform source = poseSource != null ? poseSource : transform;
        var basePose = new Pose(source.position, source.rotation);
        var baseTf = CreateTransform(Pose.identity, basePose, parentFrame, childFrame, stamp);
        if (velodyneSource == null)
        {
            return new TFMessageMsg(new[] { baseTf });
        }

        var sensorTf = CreateTransform(basePose, velodyneSource.GetPublishedFramePose(),
                                       childFrame, velodyneSource.frameId, stamp);
        return new TFMessageMsg(new[] { baseTf, sensorTf });
    }

    public static TransformStampedMsg CreateTransform(
        Pose parentWorld, Pose childWorld, string parent, string child, TimeMsg stamp)
    {
        // World positions retain metres even under scaled Unity ancestors.
        Quaternion inverseParent = Quaternion.Inverse(parentWorld.rotation);
        Vector3 position = FLU.ConvertFromRUF(inverseParent * (childWorld.position - parentWorld.position));
        Quaternion orientation = FLU.ConvertFromRUF(inverseParent * childWorld.rotation);
        return new TransformStampedMsg
        {
            header = new HeaderMsg { stamp = stamp, frame_id = parent },
            child_frame_id = child,
            transform = new TransformMsg(
                new Vector3Msg(position.x, position.y, position.z),
                new QuaternionMsg(orientation.x, orientation.y, orientation.z, orientation.w))
        };
    }

    static TimeMsg NowRosTime()
    {
        var utc = System.DateTime.UtcNow;
        int  sec  = (int)new System.DateTimeOffset(utc).ToUnixTimeSeconds();
        uint nsec = (uint)((utc.Ticks % System.TimeSpan.TicksPerSecond) * 100);
        return new TimeMsg(sec, nsec);
    }
}
