using System;
using RosMessageTypes.Geometry;
using RosMessageTypes.Ur10eRg2Moveit;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using Unity.Robotics.UrdfImporter;
using UnityEngine;

public class ConveyorBelt : MonoBehaviour
{
    public float speed = 0.005f;
    public Vector3 direction = Vector3.back;
    public bool isRunning = true;

    void Update()
    {
        if (!isRunning) return;
        transform.Translate(direction.normalized * speed * Time.deltaTime, Space.World);
    }
}

