using UnityEngine;
using Yann.UnityApriltags;

public class SceneCameraApriltagDetector : MonoBehaviour
{
    public Camera sceneCamera;
    public int width = 1920;
    public int height = 1080;
    public int depth = 24;
    public double tagSizeInMeters = 0.1651;

    public GameObject tagVisualization;

    private Camera renderCamera;
    private RenderTexture renderTexture;

    private ApriltagDetector detector;

    private GameObject[] visualTags;

    SceneCameraApriltagDetector()
    {
        detector = new ApriltagDetector(Family.Tag36h11, 64);
    }

    // Start is called once before the first execution of Update after the MonoBehaviour is created
    void Start()
    {
        renderCamera = Instantiate(sceneCamera, sceneCamera.transform.parent);
        Destroy(renderCamera.GetComponent<AudioListener>());
        renderTexture = new RenderTexture(width, height, depth);
        renderCamera.targetTexture = renderTexture;
        renderCamera.enabled = false;

        visualTags = new GameObject[64];
        for (int i = 0; i < visualTags.Length; i++)
        {
            visualTags[i] = Instantiate(tagVisualization, Vector3.zero, Quaternion.identity);
            visualTags[i].SetActive(false);
        }
    }

    private Texture2D CaptureImage()
    {
        var currentRT = RenderTexture.active;
        RenderTexture.active = renderTexture;

        renderCamera.CopyFrom(sceneCamera);
        renderCamera.targetTexture = renderTexture;
        renderCamera.Render();

        var image = new Texture2D(renderCamera.targetTexture.width, renderCamera.targetTexture.height, TextureFormat.R8, false);
        image.ReadPixels(new Rect(0, 0, renderCamera.targetTexture.width, renderCamera.targetTexture.height), 0, 0);
        image.Apply();

        RenderTexture.active = currentRT;
        return image;
    }

    private CameraIntrinsics GetIntrinsics()
    {
        var focalLength = sceneCamera.focalLength;
        var sensorSize = sceneCamera.sensorSize;
        var sensorWidthPx = width;
        var sensorHeightPx = height;

        var fx = focalLength * sensorWidthPx / sensorSize.x;
        var fy = focalLength * sensorHeightPx / sensorSize.y;
        var cx = sensorWidthPx / 2.0;
        var cy = sensorHeightPx / 2.0;

        return new CameraIntrinsics
        {
            fx = fx,
            fy = fy,
            cx = cx,
            cy = cy,
        };
    }

    // Update is called once per frame
    void Update()
    {
        for (int i = 0; i < visualTags.Length; i++)
        {
            visualTags[i].SetActive(false);
        }

        var image = CaptureImage();
        var intrinsics = GetIntrinsics();

        detector.tag_size = tagSizeInMeters;
        var tags = detector.Detect(image, intrinsics);

        for (int i = 0; i < tags.Length; i++)
        {
            var tag = tags[i];
            var corners = tag.imageCorners;
            var center = tag.imageCenter;
            var position = sceneCamera.transform.TransformPoint(tag.cameraSpacePosition);
            var rotation = sceneCamera.transform.rotation * tag.cameraSpaceRotation;
            visualTags[i].SetActive(true);
            visualTags[i].transform.position = position;
            visualTags[i].transform.rotation = rotation;
        }

        Destroy(image);
    }

    private void OnDestroy()
    {
        Destroy(renderTexture);
    }
}
