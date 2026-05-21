using System.Linq;
using System.Net;
using System.Net.NetworkInformation;
using System.Net.Sockets;
using System.Text;
using UnityEngine;
using UnityEngine.UI;

[RequireComponent(typeof(Canvas))]
public class UI : MonoBehaviour
{
    const string PanelName = "DeviceIpPanel";
    const string IpValueObjectName = "IpValue";

    [Header("Layout")]
    [SerializeField] bool useWorldSpaceWhenParented = true;
    [SerializeField] Vector3 worldLocalPosition = new(0f, 0.12f, 0.05f);
    [SerializeField] Vector3 worldLocalEulerAngles = new(45f, 0f, 0f);
    [SerializeField] float worldCanvasScale = 0.001f;
    [SerializeField] bool faceMainCamera = true;

    [Header("Content")]
    [SerializeField] Text ipValueLabel;
    [SerializeField] float refreshIntervalSeconds = 2f;

    Text _ipLabel;
    float _nextRefreshTime;
    bool _worldSpace;
    Camera _eventCamera;

    void Awake()
    {
        _worldSpace = useWorldSpaceWhenParented && transform.parent != null;
        EnsureCanvas();

        if (ipValueLabel == null)
            ipValueLabel = FindIpLabel();

        if (ipValueLabel == null)
            BuildDefaultPanel();

        _ipLabel = ipValueLabel;
    }

    void OnEnable()
    {
        RefreshIp();
        _nextRefreshTime = Time.unscaledTime + refreshIntervalSeconds;
    }

    void LateUpdate()
    {
        if (!_worldSpace || !faceMainCamera || _eventCamera == null)
            return;

        var toCamera = _eventCamera.transform.position - transform.position;
        if (toCamera.sqrMagnitude < 0.0001f)
            return;

        transform.rotation = Quaternion.LookRotation(-toCamera, Vector3.up);
    }

    void Update()
    {
        if (Time.unscaledTime < _nextRefreshTime)
            return;

        _nextRefreshTime = Time.unscaledTime + refreshIntervalSeconds;
        RefreshIp();
    }

    void RefreshIp()
    {
        if (_ipLabel == null)
            return;

        _ipLabel.text = GetDeviceIpAddress();
    }

    void EnsureCanvas()
    {
        var canvas = GetComponent<Canvas>();
        var rectTransform = (RectTransform)transform;

        if (_worldSpace)
            ApplyWorldSpaceCanvas(canvas, rectTransform);
        else
            ApplyScreenOverlayCanvas(canvas);
    }

    void ApplyWorldSpaceCanvas(Canvas canvas, RectTransform rectTransform)
    {
        _eventCamera = FindEventCamera();

        canvas.renderMode = RenderMode.WorldSpace;
        canvas.worldCamera = _eventCamera;
        canvas.sortingOrder = 100;

        rectTransform.sizeDelta = new Vector2(280f, 80f);
        rectTransform.localPosition = worldLocalPosition;
        rectTransform.localRotation = Quaternion.Euler(worldLocalEulerAngles);
        rectTransform.localScale = Vector3.one * worldCanvasScale;

        var scaler = GetComponent<CanvasScaler>();
        if (scaler == null)
            scaler = gameObject.AddComponent<CanvasScaler>();

        scaler.uiScaleMode = CanvasScaler.ScaleMode.ConstantPixelSize;
        scaler.scaleFactor = 1f;
    }

    void ApplyScreenOverlayCanvas(Canvas canvas)
    {
        _eventCamera = null;

        canvas.renderMode = RenderMode.ScreenSpaceOverlay;
        canvas.worldCamera = null;
        canvas.sortingOrder = 100;

        var scaler = GetComponent<CanvasScaler>();
        if (scaler == null)
            scaler = gameObject.AddComponent<CanvasScaler>();

        scaler.uiScaleMode = CanvasScaler.ScaleMode.ScaleWithScreenSize;
        scaler.referenceResolution = new Vector2(1920, 1080);
        scaler.matchWidthOrHeight = 0.5f;
    }

    static Camera FindEventCamera()
    {
        if (Camera.main != null)
            return Camera.main;

        var cameras = Object.FindObjectsByType<Camera>(FindObjectsSortMode.None);
        foreach (var camera in cameras)
        {
            if (camera.enabled && camera.gameObject.activeInHierarchy)
                return camera;
        }

        return null;
    }

    Text FindIpLabel()
    {
        var panel = transform.Find(PanelName);
        if (panel == null)
            return null;

        var ipTransform = panel.Find(IpValueObjectName);
        return ipTransform != null ? ipTransform.GetComponent<Text>() : null;
    }

    void BuildDefaultPanel()
    {
        var font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");

        var panelGo = new GameObject(PanelName, typeof(RectTransform), typeof(Image));
        panelGo.transform.SetParent(transform, false);

        var panelRect = panelGo.GetComponent<RectTransform>();
        if (_worldSpace)
        {
            panelRect.anchorMin = Vector2.zero;
            panelRect.anchorMax = Vector2.one;
            panelRect.offsetMin = Vector2.zero;
            panelRect.offsetMax = Vector2.zero;
        }
        else
        {
            panelRect.anchorMin = new Vector2(0f, 1f);
            panelRect.anchorMax = new Vector2(0f, 1f);
            panelRect.pivot = new Vector2(0f, 1f);
            panelRect.anchoredPosition = new Vector2(16f, -16f);
            panelRect.sizeDelta = new Vector2(280f, 80f);
        }

        var panelImage = panelGo.GetComponent<Image>();
        panelImage.color = new Color(20f / 255f, 24f / 255f, 32f / 255f, 0.92f);
        panelImage.raycastTarget = false;

        var titleGo = CreateTextChild(panelGo.transform, "Title", font, "Device IP", 14, FontStyle.Bold,
            new Color(200f / 255f, 210f / 255f, 225f / 255f));
        var titleRect = titleGo.GetComponent<RectTransform>();
        titleRect.anchorMin = new Vector2(0f, 1f);
        titleRect.anchorMax = new Vector2(1f, 1f);
        titleRect.pivot = new Vector2(0f, 1f);
        titleRect.anchoredPosition = new Vector2(16f, -12f);
        titleRect.sizeDelta = new Vector2(-32f, 22f);

        var ipGo = CreateTextChild(panelGo.transform, IpValueObjectName, font, "...", 18, FontStyle.Normal,
            new Color(120f / 255f, 200f / 255f, 255f / 255f));
        var ipRect = ipGo.GetComponent<RectTransform>();
        ipRect.anchorMin = new Vector2(0f, 0f);
        ipRect.anchorMax = new Vector2(1f, 1f);
        ipRect.pivot = new Vector2(0f, 1f);
        ipRect.offsetMin = new Vector2(16f, 12f);
        ipRect.offsetMax = new Vector2(-16f, -40f);

        var ipText = ipGo.GetComponent<Text>();
        ipText.horizontalOverflow = HorizontalWrapMode.Wrap;
        ipText.verticalOverflow = VerticalWrapMode.Overflow;

        ipValueLabel = ipText;
    }

    static GameObject CreateTextChild(Transform parent, string objectName, Font font, string text, int fontSize,
        FontStyle fontStyle, Color color)
    {
        var go = new GameObject(objectName, typeof(RectTransform), typeof(Text));
        go.transform.SetParent(parent, false);

        var label = go.GetComponent<Text>();
        label.font = font;
        label.text = text;
        label.fontSize = fontSize;
        label.fontStyle = fontStyle;
        label.color = color;
        label.alignment = TextAnchor.UpperLeft;
        label.raycastTarget = false;
        label.supportRichText = false;

        return go;
    }

    static string GetDeviceIpAddress()
    {
        var addresses = new StringBuilder();

        foreach (var networkInterface in NetworkInterface.GetAllNetworkInterfaces())
        {
            if (networkInterface.OperationalStatus != OperationalStatus.Up)
                continue;

            if (networkInterface.NetworkInterfaceType == NetworkInterfaceType.Loopback)
                continue;

            var properties = networkInterface.GetIPProperties();
            foreach (var address in properties.UnicastAddresses)
            {
                if (address.Address.AddressFamily != AddressFamily.InterNetwork)
                    continue;

                if (IPAddress.IsLoopback(address.Address))
                    continue;

                if (addresses.Length > 0)
                    addresses.AppendLine();

                addresses.Append(address.Address);
            }
        }

        if (addresses.Length > 0)
            return addresses.ToString().TrimEnd();

        try
        {
            var hostEntry = Dns.GetHostEntry(Dns.GetHostName());
            var fallback = hostEntry.AddressList
                .FirstOrDefault(ip => ip.AddressFamily == AddressFamily.InterNetwork && !IPAddress.IsLoopback(ip));

            if (fallback != null)
                return fallback.ToString();
        }
        catch
        {
            // Dns fallback can fail on some Android builds.
        }

        return "No network";
    }
}
