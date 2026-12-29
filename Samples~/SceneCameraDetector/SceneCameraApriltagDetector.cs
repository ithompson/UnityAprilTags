using System.Collections.Generic;
using UnityEngine;
using Yann.UnityApriltags;

/// <summary>
/// Renders <see cref="sceneCamera"/> offscreen every frame, detects tags in the render on a worker thread and
/// places a <see cref="tagVisualization"/> instance on each detected tag. A Unity Quad textured with the tag
/// lines up with the real one, because detections use the Quad's axes (+Z into the tag).
/// </summary>
public class SceneCameraApriltagDetector : MonoBehaviour
{
    public Camera sceneCamera;
    public int width = 1920;
    public int height = 1440;
    public double tagSizeInMeters = 0.1651;
    public Family family = Family.Tag36h11;

    public GameObject tagVisualization;

    private CameraGrayCapture capture;
    private TagDetectionWorker worker;
    private readonly List<GameObject> visualTags = new List<GameObject>();

    void Awake()
    {
        var detector = new ApriltagDetector(family, 64) { tagSize = tagSizeInMeters };
        worker = new TagDetectionWorker(detector);
        capture = new CameraGrayCapture(width, height);
    }

    void Update()
    {
        if (worker.TryGetResult(out var frame))
        {
            for (int i = 0; i < frame.detections.Count; i++)
            {
                if (i >= visualTags.Count)
                    visualTags.Add(Instantiate(tagVisualization));
                var pose = frame.GetWorldPose(frame.detections[i]);
                visualTags[i].transform.SetPositionAndRotation(pose.position, pose.rotation);
                visualTags[i].SetActive(true);
            }
            for (int i = frame.detections.Count; i < visualTags.Count; i++)
                visualTags[i].SetActive(false);
        }

        capture.TryCapture(sceneCamera, worker, Time.frameCount);
    }

    void OnDestroy()
    {
        capture?.Dispose();
        worker?.Dispose();
    }
}
