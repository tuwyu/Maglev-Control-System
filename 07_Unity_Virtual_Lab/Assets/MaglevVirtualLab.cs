
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;
using UnityEngine.Rendering;

public sealed class MaglevVirtualLab : MonoBehaviour
{
    // =========================================================
    // 01. PHYSICAL SYSTEM PARAMETERS
    // =========================================================

    const double M = 0.068;
    const double G = 9.81;
    const double Km = 6.53e-5;

    const double Rc = 10.0;
    const double Rs = 1.0;
    const double Lc = 0.4125;

    const double Xe = 0.01;
    const double Radius = 0.0127;

    const double Dt = 0.001;
    const double NoiseStd = 1e-5;

    const double VoltageMax = 24.0;
    const double CurrentLimit = 3.0;

    const double MinGap = 0.002;
    const double MaxGap = 0.040;

    static readonly double Ie =
        Math.Sqrt(2 * M * G * Xe * Xe / Km);

    static readonly double Ve = (Rc + Rs) * Ie;

    // =========================================================
    // 02. CONTROLLER AND OBSERVER GAINS
    // =========================================================

    // Pole placement with integral action
    static readonly double[] PP =
    {
        -19075.2120,
        -390.540888,
        68.2,
        86843.8396
    };

    // Linear quadratic integral controller
    static readonly double[] LQI =
    {
        -19248.3158,
        -427.984385,
        60.1867899,
        100000.0
    };

    // Full-order Luenberger observer
    static readonly double[] Obs =
    {
        165.333333333,
        9585.111111111,
        -3094.58616318
    };

    // =========================================================
    // 03. SYSTEM STATES
    // =========================================================

    struct State
    {
        public double x, v, i, xi;
        public double hx, hv, hi;

        public State(
            double x, double v, double i,
            double xi, double hx,
            double hv, double hi)
        {
            this.x = x;
            this.v = v;
            this.i = i;
            this.xi = xi;

            this.hx = hx;
            this.hv = hv;
            this.hi = hi;
        }

        public static State operator +(State a, State b)
        {
            return new State(
                a.x + b.x,
                a.v + b.v,
                a.i + b.i,
                a.xi + b.xi,
                a.hx + b.hx,
                a.hv + b.hv,
                a.hi + b.hi
            );
        }

        public static State operator *(State a, double k)
        {
            return new State(
                a.x * k,
                a.v * k,
                a.i * k,
                a.xi * k,
                a.hx * k,
                a.hv * k,
                a.hi * k
            );
        }
    }

    struct Sample
    {
        public double t;
        public double x, r, ym, xhat;
        public double v, i, u;
        public double vhat, ihat;
        public double fd, fm, acceleration;
    }

    State s;

    double simTime;
    double accumulator;
    double noise;
    double voltage;
    double pulseUntil;
    double peakI;
    double peakV;

    bool running;
    bool lqi = true;
    bool sensorNoise = true;
    bool constantForce;
    bool tripped;
    bool closeView;

    float referenceMm = 10.5f;
    float speed = 0.5f;

    int steps;
    int selectedGraph;

    System.Random rng;

    readonly List<Sample> history =
        new List<Sample>();

    readonly List<Sample> records =
        new List<Sample>();

    const int MaxRecords = 200000;

    Transform ball;
    Transform refMarker;

    Camera cam;

    string status = "Ready to start experiment.";

    const float Scale = 20f;
    const float PoleY = 2.4f;

    // =========================================================
    // 04. INTERFACE THEME
    // =========================================================

    readonly Color navy =
        new Color(.045f, .075f, .13f);

    readonly Color panel =
        new Color(.075f, .12f, .19f);

    readonly Color card =
        new Color(.10f, .16f, .24f);

    readonly Color teal =
        new Color(.26f, .87f, .78f);

    readonly Color blue =
        new Color(.32f, .64f, 1f);

    readonly Color orange =
        new Color(1f, .69f, .29f);

    readonly Color purple =
        new Color(.76f, .62f, 1f);

    readonly Color muted =
        new Color(.65f, .73f, .83f);

    readonly Color white =
        new Color(.93f, .96f, 1f);

    readonly Color red =
        new Color(1f, .40f, .40f);

    GUIStyle title;
    GUIStyle heading;
    GUIStyle label;
    GUIStyle small;
    GUIStyle metric;
    GUIStyle button;
    GUIStyle section;
    GUIStyle toggle;

    readonly string[] graphButtons =
    {
        "Voltage",
        "Current",
        "Velocity",
        "Force",
        "Accel."
    };

    readonly string[] graphTitles =
    {
        "Applied control voltage [V]",
        "Coil current [A]",
        "Ball velocity [mm/s]",
        "Magnetic force [N]",
        "Ball acceleration [m/s²]"
    };

    // =========================================================
    // 05. AUTOMATIC SCENE INITIALIZATION
    // =========================================================

    [RuntimeInitializeOnLoadMethod(
        RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Boot()
    {
        if (FindAnyObjectByType<MaglevVirtualLab>() == null)
        {
            new GameObject("Maglev Virtual Laboratory")
                .AddComponent<MaglevVirtualLab>();
        }
    }

    void Start()
    {
        Application.targetFrameRate = 60;

        BuildScene();
        ResetRun();
    }

    void ResetRun()
    {
        // Same initial conditions for both controllers.
        s = new State(
            Xe, 0, Ie, 0,
            .0001, 0, 0
        );

        rng = new System.Random(42);

        simTime = 0;
        accumulator = 0;
        steps = 0;

        noise = 0;
        voltage = Ve;

        pulseUntil = 0;
        constantForce = false;

        tripped = false;
        running = false;

        peakI = Ie;
        peakV = Ve;

        history.Clear();
        records.Clear();

        Record(0);
        UpdateVisuals();

        status = "Initial gap: 10 mm. Press Run.";
    }

    void SelectController(bool useLQI)
    {
        if (lqi == useLQI)
            return;

        lqi = useLQI;

        ResetRun();

        status = lqi
            ? "LQI selected. Experiment reset."
            : "Pole placement selected. Experiment reset.";
    }

    // =========================================================
    // 06. SENSOR AND DISTURBANCE MODELS
    // =========================================================

    double Gaussian()
    {
        double a = 1 - rng.NextDouble();
        double b = rng.NextDouble();

        return Math.Sqrt(-2 * Math.Log(a))
            * Math.Cos(2 * Math.PI * b);
    }

    double Disturbance
    {
        get
        {
            if (constantForce || simTime < pulseUntil)
                return .05 * M * G;

            return 0;
        }
    }

    double MagneticForce(State a)
    {
        // Numerical protection against division by zero.
        double gap = Math.Max(MinGap * .5, a.x);

        return Km * a.i * a.i
            / (2 * gap * gap);
    }

    // =========================================================
    // 07. CONTROL LAW
    // =========================================================

    double Control(State a)
    {
        double[] k = lqi ? LQI : PP;

        double raw =
            Ve
            - k[0] * a.hx
            - k[1] * a.hv
            - k[2] * a.hi
            - k[3] * a.xi;

        return Math.Max(
            -VoltageMax,
            Math.Min(VoltageMax, raw)
        );
    }

    // =========================================================
    // 08. NONLINEAR PLANT AND LINEAR OBSERVER
    // =========================================================

    State Derivative(State a, double n, double fd)
    {
        double u = Control(a);

        double ym = a.x + n;
        double fm = MagneticForce(a);

        double innovation =
            ym - Xe - a.hx;

        return new State(

            // Position derivative
            a.v,

            // Mechanical dynamics
            G - fm / M + fd / M,

            // Electrical dynamics
            (u - (Rc + Rs) * a.i) / Lc,

            // Integral tracking error
            referenceMm * .001 - ym,

            // Estimated position deviation
            a.hv + Obs[0] * innovation,

            // Estimated velocity
            (2 * G / Xe) * a.hx
            - (2 * G / Ie) * a.hi
            + Obs[1] * innovation,

            // Estimated current deviation
            -(Rc + Rs) / Lc * a.hi
            + (u - Ve) / Lc
            + Obs[2] * innovation
        );
    }

    // =========================================================
    // 09. RK4 NUMERICAL SOLVER
    // =========================================================

    bool IsFinite(double value)
    {
        return !double.IsNaN(value)
            && !double.IsInfinity(value);
    }

    bool ValidState(State a)
    {
        return IsFinite(a.x)
            && IsFinite(a.v)
            && IsFinite(a.i)
            && IsFinite(a.xi)
            && IsFinite(a.hx)
            && IsFinite(a.hv)
            && IsFinite(a.hi);
    }

    void Step()
    {
        double draw = Gaussian();

        noise = sensorNoise
            ? NoiseStd * draw
            : 0;

        double fd = Disturbance;

        State a = Derivative(s, noise, fd);

        State b = Derivative(
            s + a * (Dt * .5),
            noise, fd
        );

        State c = Derivative(
            s + b * (Dt * .5),
            noise, fd
        );

        State d = Derivative(
            s + c * Dt,
            noise, fd
        );

        State next =
            s + (a + b * 2 + c * 2 + d)
            * (Dt / 6);

        if (!ValidState(next))
        {
            running = false;
            tripped = true;

            status = "Numerical limit reached. Reset required.";
            return;
        }

        s = next;

        simTime += Dt;
        steps++;

        voltage = Control(s);

        peakI = Math.Max(
            peakI, Math.Abs(s.i));

        peakV = Math.Max(
            peakV, Math.Abs(voltage));

        if (s.x < MinGap
            || s.x > MaxGap
            || Math.Abs(s.i) > CurrentLimit)
        {
            running = false;
            tripped = true;

            status =
                "Travel/current limit reached. Reset required.";
        }

        if (steps % 5 == 0 || tripped)
            Record(fd);
    }

    void Record(double fd)
    {
        double fm = MagneticForce(s);

        Sample a = new Sample
        {
            t = simTime,

            x = s.x * 1000,
            r = referenceMm,

            ym = (s.x + noise) * 1000,
            xhat = (Xe + s.hx) * 1000,

            v = s.v * 1000,
            i = s.i,
            u = voltage,

            vhat = s.hv * 1000,
            ihat = Ie + s.hi,

            fd = fd,
            fm = fm,

            acceleration =
                G - fm / M + fd / M
        };

        history.Add(a);

        // Keep approximately eight seconds of live data.
        if (history.Count > 1601)
            history.RemoveAt(0);

        if (records.Count < MaxRecords)
            records.Add(a);
    }

    void Update()
    {
        if (!running || tripped)
            return;

        accumulator +=
            Math.Min(.1, Time.unscaledDeltaTime)
            * speed;

        int count = 0;

        while (accumulator >= Dt
            && count < 200
            && running)
        {
            Step();

            accumulator -= Dt;
            count++;
        }

        UpdateVisuals();
    }

    // =========================================================
    // 10. THREE-DIMENSIONAL VISUALIZATION
    // =========================================================

    void UpdateVisuals()
    {
        if (ball != null)
        {
            double visibleGap =
                Math.Max(MinGap,
                    Math.Min(MaxGap, s.x));

            ball.localPosition = new Vector3(
                0,
                PoleY
                - (float)(visibleGap + Radius) * Scale,
                0
            );
        }

        if (refMarker != null)
        {
            refMarker.localPosition = new Vector3(
                .44f,
                PoleY
                - (referenceMm * .001f
                + (float)Radius) * Scale,
                0
            );
        }

        if (cam != null)
        {
            if (closeView)
            {
                cam.transform.position =
                    new Vector3(2.1f, 2.2f, -5f);

                cam.transform.LookAt(
                    new Vector3(0, 2.02f, 0));

                cam.orthographicSize = .72f;
            }
            else
            {
                cam.transform.position =
                    new Vector3(3.8f, 3.0f, -7f);

                cam.transform.LookAt(
                    new Vector3(0, 1.57f, 0));

                cam.orthographicSize = 1.90f;
            }
        }
    }

    Material MakeMaterial(
        Color color,
        float metal = 0,
        float smooth = .45f)
    {
        Shader shader =
            GraphicsSettings.currentRenderPipeline != null
            ? Shader.Find("Universal Render Pipeline/Lit")
            : Shader.Find("Standard");

        if (shader == null)
            shader = Shader.Find("Standard");

        if (shader == null)
            shader = Shader.Find("Unlit/Color");

        Material mat = new Material(shader);

        if (mat.HasProperty("_BaseColor"))
            mat.SetColor("_BaseColor", color);

        if (mat.HasProperty("_Color"))
            mat.SetColor("_Color", color);

        if (mat.HasProperty("_Metallic"))
            mat.SetFloat("_Metallic", metal);

        if (mat.HasProperty("_Smoothness"))
            mat.SetFloat("_Smoothness", smooth);

        if (mat.HasProperty("_Glossiness"))
            mat.SetFloat("_Glossiness", smooth);

        return mat;
    }

    Transform Part(
        string objectName,
        PrimitiveType type,
        Vector3 position,
        Vector3 size,
        Material mat)
    {
        GameObject go =
            GameObject.CreatePrimitive(type);

        go.name = objectName;

        go.transform.SetParent(transform, false);
        go.transform.localPosition = position;
        go.transform.localScale = size;

        go.GetComponent<Renderer>()
            .sharedMaterial = mat;

        Collider col = go.GetComponent<Collider>();

        if (col != null)
            Destroy(col);

        return go.transform;
    }

    void AddLight(
        string objectName,
        Vector3 rotation,
        float intensity,
        Color color)
    {
        GameObject go =
            new GameObject(objectName);

        go.transform.SetParent(transform, false);

        go.transform.rotation =
            Quaternion.Euler(rotation);

        Light light = go.AddComponent<Light>();

        light.type = LightType.Directional;
        light.intensity = intensity;
        light.color = color;
    }

    void BuildScene()
    {
        foreach (Camera c in Camera.allCameras)
            c.enabled = false;

        foreach (Light light in FindObjectsByType<Light>(
            FindObjectsSortMode.None))
            light.enabled = false;

        GameObject cameraObject =
            new GameObject("Laboratory Camera");

        cameraObject.transform.SetParent(
            transform, false);

        cam = cameraObject.AddComponent<Camera>();

        cam.orthographic = true;

        cam.nearClipPlane = .01f;
        cam.farClipPlane = 100;

        cam.clearFlags =
            CameraClearFlags.SolidColor;

        cam.backgroundColor = navy;

        // Dedicated viewport between header and telemetry.
        cam.rect = new Rect(
            0, .18f, .5875f, .68f);

        cam.depth = 10;

        RenderSettings.ambientMode =
            AmbientMode.Flat;

        RenderSettings.ambientLight =
            new Color(.48f, .52f, .60f);

        AddLight(
            "Key Light",
            new Vector3(40, -35, 0),
            1.25f,
            new Color(1f, .93f, .85f)
        );

        AddLight(
            "Fill Light",
            new Vector3(25, 140, 0),
            .75f,
            new Color(.65f, .8f, 1f)
        );

        Material frame = MakeMaterial(
            new Color(.08f, .29f, .59f),
            .35f, .55f
        );

        Material baseMat = MakeMaterial(
            new Color(.13f, .19f, .28f), .15f
        );

        Material core = MakeMaterial(
            new Color(.18f, .21f, .26f), .60f
        );

        Material copper = MakeMaterial(
            new Color(.72f, .32f, .11f),
            .65f, .52f
        );

        Material steel = MakeMaterial(
            new Color(.76f, .80f, .86f),
            .55f, .70f
        );

        Material marker = MakeMaterial(teal);

        // Base platform
        Part("Base Platform",
            PrimitiveType.Cube,
            new Vector3(0, .14f, 0),
            new Vector3(2.25f, .28f, 1.65f),
            baseMat);

        // Apparatus frame
        Part("Left Support",
            PrimitiveType.Cube,
            new Vector3(-.9f, 1.68f, .12f),
            new Vector3(.17f, 2.82f, .25f),
            frame);

        Part("Right Support",
            PrimitiveType.Cube,
            new Vector3(.9f, 1.68f, .12f),
            new Vector3(.17f, 2.82f, .25f),
            frame);

        Part("Upper Frame",
            PrimitiveType.Cube,
            new Vector3(0, 3.03f, .12f),
            new Vector3(1.98f, .18f, .34f),
            frame);

        // Electromagnet
        Part("Magnetic Core",
            PrimitiveType.Cylinder,
            new Vector3(0, 2.7f, 0),
            new Vector3(.66f, .24f, .66f),
            core);

        for (int j = 0; j < 12; j++)
        {
            Part(
                "Copper Winding " + j,
                PrimitiveType.Cylinder,
                new Vector3(
                    0, 2.55f + j * .026f, 0),
                new Vector3(.83f, .011f, .83f),
                copper
            );
        }

        Part("Pole Face",
            PrimitiveType.Cylinder,
            new Vector3(0, PoleY + .065f, 0),
            new Vector3(.52f, .065f, .52f),
            core);

        // Illustrative position sensor
        Part("Optical Sensor",
            PrimitiveType.Cube,
            new Vector3(0, .42f, 0),
            new Vector3(.4f, .28f, .36f),
            core);

        Part("Sensor Aperture",
            PrimitiveType.Cylinder,
            new Vector3(0, .57f, 0),
            new Vector3(.14f, .012f, .14f),
            marker);

        // Levitated steel ball
        float diameter =
            2 * (float)Radius * Scale;

        ball = Part(
            "Levitated Steel Ball",
            PrimitiveType.Sphere,
            Vector3.zero,
            new Vector3(
                diameter, diameter, diameter),
            steel
        );

        // Reference marker
        refMarker = Part(
            "Reference Position",
            PrimitiveType.Cube,
            Vector3.zero,
            new Vector3(.26f, .013f, .025f),
            marker
        );

        // Millimetre scale marks
        for (int j = 0; j <= 20; j++)
        {
            Part(
                "Scale Tick " + j,
                PrimitiveType.Cube,
                new Vector3(
                    .66f,
                    PoleY
                    - ((.002f + j * .001f)
                    + (float)Radius) * Scale,
                    0
                ),
                new Vector3(
                    j % 5 == 0 ? .13f : .07f,
                    .006f,
                    .02f
                ),
                steel
            );
        }

        UpdateVisuals();
    }

    // =========================================================
    // 11. TYPOGRAPHY AND UI COMPONENTS
    // =========================================================

    GUIStyle TextStyle(
        int size,
        Color color,
        bool bold = false)
    {
        GUIStyle style =
            new GUIStyle(GUI.skin.label);

        style.fontSize = size;

        style.fontStyle = bold
            ? FontStyle.Bold
            : FontStyle.Normal;

        style.normal.textColor = color;

        style.clipping = TextClipping.Clip;

        return style;
    }

    void Styles()
    {
        if (title != null)
            return;

        title = TextStyle(30, white, true);
        heading = TextStyle(22, white, true);

        label = TextStyle(14, white);
        small = TextStyle(12, muted);

        metric = TextStyle(23, white, true);
        section = TextStyle(11, teal, true);

        button = new GUIStyle(GUI.skin.button);

        button.fontSize = 12;
        button.fontStyle = FontStyle.Bold;

        button.alignment =
            TextAnchor.MiddleCenter;

        button.wordWrap = false;

        toggle = new GUIStyle(GUI.skin.toggle);

        toggle.fontSize = 12;
        toggle.normal.textColor = white;
        toggle.onNormal.textColor = white;
    }

    static string Num(
        double value,
        string format = "F2")
    {
        return value.ToString(
            format,
            CultureInfo.InvariantCulture
        );
    }

    void Fill(Rect rect, Color color)
    {
        Color old = GUI.color;

        GUI.color = color;

        GUI.DrawTexture(
            rect,
            Texture2D.whiteTexture
        );

        GUI.color = old;
    }

    void Text(
        Rect rect,
        string value,
        GUIStyle style,
        Color color)
    {
        Color old = GUI.color;

        GUI.color = color;

        GUI.Label(rect, value, style);

        GUI.color = old;
    }

    void Rule(float x, float y, float width)
    {
        Fill(
            new Rect(x, y, width, 1),
            new Color(.18f, .25f, .34f)
        );
    }

    bool Action(
        Rect rect,
        string caption,
        bool active = false)
    {
        Color old = GUI.backgroundColor;

        GUI.backgroundColor = active
            ? new Color(.22f, .68f, .62f)
            : new Color(.58f, .68f, .80f);

        bool pressed =
            GUI.Button(rect, caption, button);

        GUI.backgroundColor = old;

        return pressed;
    }

    void MetricCard(
        float x,
        float y,
        float width,
        string caption,
        string value,
        string unit,
        Color accent)
    {
        Fill(
            new Rect(x, y, width, 68),
            card
        );

        Fill(
            new Rect(x, y, 3, 68),
            accent
        );

        GUI.Label(
            new Rect(
                x + 13, y + 6,
                width - 20, 19),
            caption,
            small
        );

        Text(
            new Rect(
                x + 13, y + 24,
                width - 20, 36),
            value + " " + unit,
            metric,
            accent
        );
    }

    void Legend(
        float x,
        float y,
        string caption,
        Color color)
    {
        Fill(
            new Rect(x, y + 8, 13, 3),
            color
        );

        GUI.Label(
            new Rect(x + 18, y, 120, 20),
            caption,
            small
        );
    }

    // =========================================================
    // 12. LIVE GRAPH RENDERER
    // =========================================================

    // No rotation of GUI.matrix.
    // Prevents the graph overflow issue in the first version.
    void Line(
        Vector2 a,
        Vector2 b,
        Color color,
        float width = 1)
    {
        if (Event.current.type != EventType.Repaint)
            return;

        float x = Mathf.Min(a.x, b.x);
        float y = Mathf.Min(a.y, b.y);

        Fill(
            new Rect(
                x,
                a.y - width / 2,
                Mathf.Max(width,
                    Mathf.Abs(b.x - a.x)),
                width
            ),
            color
        );

        Fill(
            new Rect(
                b.x - width / 2,
                y,
                width,
                Mathf.Max(width,
                    Mathf.Abs(b.y - a.y))
            ),
            color
        );
    }

    double GraphValue(Sample a, int graph)
    {
        switch (graph)
        {
            case 0: return a.u;
            case 1: return a.i;
            case 2: return a.v;
            case 3: return a.fm;
            case 4: return a.acceleration;

            default: return a.u;
        }
    }

    Color GraphColor(int graph)
    {
        switch (graph)
        {
            case 0: return orange;
            case 1: return teal;
            case 2: return purple;
            case 3: return blue;
            case 4: return red;

            default: return orange;
        }
    }

    void Plot(Rect area, bool position)
    {
        Fill(
            area,
            new Color(.038f, .065f, .105f)
        );

        Rect r = new Rect(
            area.x + 59,
            area.y + 12,
            area.width - 72,
            area.height - 33
        );

        if (history.Count < 2)
        {
            GUI.Label(
                new Rect(
                    area.x + 14,
                    area.y + 22,
                    area.width - 25,
                    25),
                "Press Run to start recording.",
                small
            );

            return;
        }

        double t1 = Math.Max(1, simTime);
        double t0 = Math.Max(0, t1 - 8);

        double lo = double.PositiveInfinity;
        double hi = double.NegativeInfinity;

        foreach (Sample a in history)
        {
            if (a.t < t0)
                continue;

            if (position)
            {
                lo = Math.Min(
                    lo,
                    Math.Min(
                        a.x,
                        Math.Min(a.ym, a.r)
                    )
                );

                hi = Math.Max(
                    hi,
                    Math.Max(
                        a.x,
                        Math.Max(a.ym, a.r)
                    )
                );
            }
            else
            {
                double value =
                    GraphValue(a, selectedGraph);

                lo = Math.Min(lo, value);
                hi = Math.Max(hi, value);
            }
        }

        if (!IsFinite(lo) || !IsFinite(hi))
            return;

        double minPad;

        if (position)
            minPad = .04;
        else if (selectedGraph == 0)
            minPad = .15;
        else if (selectedGraph == 1)
            minPad = .005;
        else if (selectedGraph == 3)
            minPad = .002;
        else
            minPad = .02;

        double pad = Math.Max(
            minPad,
            (hi - lo) * .10
        );

        lo -= pad;
        hi += pad;

        Color grid =
            new Color(.19f, .26f, .35f);

        // Horizontal grid and vertical axis labels.
        for (int j = 0; j <= 3; j++)
        {
            float y =
                r.y + j * r.height / 3;

            Line(
                new Vector2(r.x, y),
                new Vector2(r.xMax, y),
                grid
            );

            string format =
                !position &&
                (selectedGraph == 1
                || selectedGraph == 3)
                ? "F3"
                : "F2";

            GUI.Label(
                new Rect(
                    area.x + 5,
                    y - 8,
                    52, 18),
                Num(
                    hi - j * (hi - lo) / 3,
                    format),
                small
            );
        }

        // Vertical grid lines.
        for (int j = 0; j <= 4; j++)
        {
            float x =
                r.x + j * r.width / 4;

            Line(
                new Vector2(x, r.y),
                new Vector2(x, r.yMax),
                grid
            );
        }

        GUI.Label(
            new Rect(
                r.x,
                r.yMax + 3,
                75, 18),
            Num(t0, "F1") + " s",
            small
        );

        GUI.Label(
            new Rect(
                r.xMax - 55,
                r.yMax + 3,
                55, 18),
            Num(t1, "F1") + " s",
            small
        );

        // Reduce the number of rendered points.
        // Full recorded data remains available for CSV export.
        int stride = Math.Max(
            1,
            history.Count / 500
        );

        int curves = position ? 3 : 1;

        for (int mode = 0; mode < curves; mode++)
        {
            bool hasPrevious = false;

            Vector2 previous = Vector2.zero;

            for (int j = 0; j < history.Count;)
            {
                Sample a = history[j];

                if (a.t >= t0)
                {
                    double value = position
                        ? (mode == 0
                            ? a.ym
                            : mode == 1
                                ? a.r
                                : a.x)
                        : GraphValue(a, selectedGraph);

                    if (IsFinite(value))
                    {
                        float px =
                            r.x + (float)(
                                (a.t - t0)
                                / (t1 - t0))
                            * r.width;

                        float py =
                            r.yMax - (float)(
                                (value - lo)
                                / (hi - lo))
                            * r.height;

                        Vector2 point =
                            new Vector2(
                                Mathf.Clamp(
                                    px,
                                    r.x + 1,
                                    r.xMax - 1),
                                Mathf.Clamp(
                                    py,
                                    r.y + 1,
                                    r.yMax - 1)
                            );

                        Color lineColor = position
                            ? (mode == 0
                                ? muted
                                : mode == 1
                                    ? teal
                                    : blue)
                            : GraphColor(selectedGraph);

                        if (hasPrevious)
                        {
                            Line(
                                previous,
                                point,
                                lineColor,
                                mode == 0 ? 1 : 1.6f
                            );
                        }

                        previous = point;
                        hasPrevious = true;
                    }
                    else
                    {
                        hasPrevious = false;
                    }
                }

                if (j == history.Count - 1)
                    break;

                j = Math.Min(
                    history.Count - 1,
                    j + stride
                );
            }
        }
    }

    // =========================================================
    // 13. MAIN APPLICATION INTERFACE
    // =========================================================

    void OnGUI()
    {
        Styles();

        Matrix4x4 oldMatrix = GUI.matrix;

        GUI.matrix = Matrix4x4.TRS(
            Vector3.zero,
            Quaternion.identity,
            new Vector3(
                Screen.width / 1200f,
                Screen.height / 760f,
                1)
        );

        DrawModelPanel();
        DrawControlPanel();

        if (Action(new Rect(595, 17, 85, 27), "Exit"))
        {
            Application.Quit();
        }

        if (Event.current.type == EventType.KeyDown
            && Event.current.keyCode == KeyCode.Escape)
        {
            Application.Quit();
            Event.current.Use();
        }

        GUI.matrix = oldMatrix;
    }

    // =========================================================
    // 14. LEFT PANEL: MODEL AND TELEMETRY
    // =========================================================

    void DrawModelPanel()
    {
        Fill(
            new Rect(0, 0, 705, 107),
            navy
        );

        Fill(
            new Rect(24, 17, 4, 67),
            teal
        );

        GUI.Label(
            new Rect(38, 12, 655, 23),
            "CONTROL SYSTEMS LABORATORY  /  01",
            section
        );

        GUI.Label(
            new Rect(36, 33, 650, 43),
            "Magnetic Levitation",
            title
        );

        GUI.Label(
            new Rect(38, 77, 650, 24),
            "Single-axis nonlinear model  |  Quanser-inspired apparatus",
            small
        );

        // Model viewport is handled by the 3D camera.

        Fill(
            new Rect(0, 623, 705, 137),
            navy
        );

        MetricCard(
            24, 633, 211,
            "AIR GAP  /  x",
            Num(s.x * 1000, "F3"),
            "mm",
            blue
        );

        MetricCard(
            247, 633, 211,
            "COIL CURRENT  /  i",
            Num(s.i, "F3"),
            "A",
            teal
        );

        MetricCard(
            470, 633, 211,
            "APPLIED VOLTAGE  /  V",
            Num(voltage),
            "V",
            orange
        );

        string runState = tripped
            ? "LIMIT REACHED"
            : running
                ? "RUNNING"
                : "PAUSED";

        Color stateColor = tripped
            ? red
            : running
                ? teal
                : muted;

        Fill(
            new Rect(25, 714, 7, 7),
            stateColor
        );

        Text(
            new Rect(39, 706, 145, 24),
            runState,
            label,
            stateColor
        );

        GUI.Label(
            new Rect(185, 706, 490, 24),

            "t = " + Num(simTime, "F3")
            + " s    |    RK4: 1 ms    |    "
            + (lqi ? "LQI" : "Pole placement + I")
            + " + Observer",

            small
        );

        GUI.Label(
            new Rect(24, 732, 660, 23),
            "Nominal simulation model - not a calibrated digital twin.",
            small
        );
    }

    // =========================================================
    // 15. RIGHT PANEL: EXPERIMENT CONTROL
    // =========================================================

    void DrawControlPanel()
    {
        Fill(
            new Rect(705, 0, 495, 760),
            panel
        );

        Fill(
            new Rect(705, 0, 1, 760),
            new Color(.20f, .28f, .37f)
        );

        GUI.Label(
            new Rect(724, 10, 456, 33),
            "Experiment Control",
            heading
        );

        // -----------------------------------------------------
        // CONTROLLER SELECTION
        // -----------------------------------------------------

        GUI.Label(
            new Rect(724, 45, 456, 20),
            "01  /  CONTROLLER & REFERENCE",
            section
        );

        if (Action(
            new Rect(724, 68, 222, 31),
            "Pole Placement + I",
            !lqi))
        {
            SelectController(false);
        }

        if (Action(
            new Rect(954, 68, 226, 31),
            "LQR + Integral (LQI)",
            lqi))
        {
            SelectController(true);
        }

        Text(
            new Rect(724, 104, 456, 19),

            lqi
                ? "ACTIVE: Linear Quadratic Integral Control"
                : "ACTIVE: Pole Placement with Integral Action",

            small,
            teal
        );

        GUI.Label(
            new Rect(724, 124, 456, 19),

            lqi
                ? "Quadratic cost optimization | State and input weighting"
                : "Closed-loop pole assignment | Target transient response",

            small
        );

        GUI.Label(
            new Rect(724, 143, 456, 19),
            "Full-order Luenberger observer active in both modes.",
            small
        );

        // -----------------------------------------------------
        // REFERENCE POSITION
        // -----------------------------------------------------

        GUI.Label(
            new Rect(724, 166, 290, 21),
            "Reference air gap",
            label
        );

        Text(
            new Rect(1060, 166, 120, 21),
            Num(referenceMm) + " mm",
            label,
            teal
        );

        float newReference =
            GUI.HorizontalSlider(
                new Rect(727, 190, 450, 18),
                referenceMm,
                9f,
                11f
            );

        if (newReference != referenceMm)
        {
            referenceMm = newReference;
            UpdateVisuals();
        }

        if (Action(
            new Rect(724, 210, 147, 25),
            "10.00 mm",
            Mathf.Abs(referenceMm - 10f) < .001f))
        {
            referenceMm = 10f;
            UpdateVisuals();
        }

        if (Action(
            new Rect(879, 210, 147, 25),
            "10.50 mm",
            Mathf.Abs(referenceMm - 10.5f) < .001f))
        {
            referenceMm = 10.5f;
            UpdateVisuals();
        }

        if (Action(
            new Rect(1034, 210, 146, 25),
            "11.00 mm",
            Mathf.Abs(referenceMm - 11f) < .001f))
        {
            referenceMm = 11f;
            UpdateVisuals();
        }

        Rule(724, 244, 456);

        // -----------------------------------------------------
        // EXPERIMENTAL CONDITIONS
        // -----------------------------------------------------

        GUI.Label(
            new Rect(724, 250, 456, 20),
            "02  /  TEST CONDITIONS",
            section
        );

        sensorNoise = GUI.Toggle(
            new Rect(725, 273, 451, 20),
            sensorNoise,
            " Position sensor noise (SD = 10 µm)",
            toggle
        );

        constantForce = GUI.Toggle(
            new Rect(725, 294, 451, 20),
            constantForce,
            " Constant downward force (+5% of weight)",
            toggle
        );

        bool zoom = GUI.Toggle(
            new Rect(725, 315, 451, 20),
            closeView,
            " Close-up view of levitation gap",
            toggle
        );

        if (zoom != closeView)
        {
            closeView = zoom;
            UpdateVisuals();
        }

        GUI.Label(
            new Rect(724, 338, 170, 22),
            "Playback: " + Num(speed) + "x",
            small
        );

        speed = GUI.HorizontalSlider(
            new Rect(900, 342, 277, 18),
            speed,
            .1f,
            1f
        );

        bool oldEnabled = GUI.enabled;

        GUI.enabled = oldEnabled && !tripped;

        if (Action(
            new Rect(724, 366, 147, 29),
            running ? "Pause" : "Run",
            true))
        {
            running = !running;

            status = running
                ? "Experiment running."
                : "Experiment paused.";
        }

        GUI.enabled = oldEnabled;

        if (Action(
            new Rect(879, 366, 147, 29),
            "Reset"))
        {
            ResetRun();
        }

        GUI.enabled = oldEnabled && !tripped;

        if (Action(
            new Rect(1034, 366, 146, 29),
            "Force Pulse (0.2 s)"))
        {
            pulseUntil = simTime + .2;

            status =
                "Downward disturbance: 5% of weight.";
        }

        GUI.enabled = oldEnabled;

        Rule(724, 403, 456);

        // -----------------------------------------------------
        // LIVE POSITION RESPONSE
        // -----------------------------------------------------

        GUI.Label(
            new Rect(724, 407, 456, 19),
            "03  /  LIVE RESPONSE",
            section
        );

        GUI.Label(
            new Rect(724, 427, 200, 22),
            "Air gap [mm]",
            label
        );

        Text(
            new Rect(938, 428, 245, 20),
            "Error (r - x): "
            + Num(referenceMm - s.x * 1000, "F3")
            + " mm",
            small,
            teal
        );

        Legend(724, 449, "Actual", blue);
        Legend(865, 449, "Reference", teal);
        Legend(1020, 449, "Measured", muted);

        Plot(
            new Rect(724, 471, 456, 99),
            true
        );

        // -----------------------------------------------------
        // SELECTABLE SECOND GRAPH
        // -----------------------------------------------------

        for (int j = 0; j < graphButtons.Length; j++)
        {
            if (Action(
                new Rect(
                    724 + j * 92,
                    577,
                    88,
                    24),
                graphButtons[j],
                selectedGraph == j))
            {
                selectedGraph = j;
            }
        }

        Text(
            new Rect(724, 604, 456, 20),
            graphTitles[selectedGraph],
            label,
            GraphColor(selectedGraph)
        );

        Plot(
            new Rect(724, 626, 456, 77),
            false
        );

        // -----------------------------------------------------
        // DATA EXPORT AND EXPERIMENT STATUS
        // -----------------------------------------------------

        if (Action(
            new Rect(724, 711, 456, 27),
            "Export Response Data (.csv)"))
        {
            ExportCsv();
        }

        GUI.Label(
            new Rect(724, 741, 456, 19),
            status,
            small
        );

        // Additional live information in the left viewport.
        DrawSystemInformation();
    }

    // =========================================================
    // 16. LIVE SYSTEM INFORMATION
    // =========================================================

    void DrawSystemInformation()
    {
        Fill(
            new Rect(24, 117, 188, 154),
            panel
        );

        GUI.Label(
            new Rect(35, 123, 170, 22),
            "SYSTEM TELEMETRY",
            section
        );

        GUI.Label(
            new Rect(35, 149, 170, 20),
            "Estimated air gap",
            small
        );

        GUI.Label(
            new Rect(35, 169, 170, 24),
            Num(
                (Xe + s.hx) * 1000,
                "F3") + " mm",
            label
        );

        GUI.Label(
            new Rect(35, 195, 170, 20),
            "Velocity: "
            + Num(s.v * 1000)
            + " mm/s",
            small
        );

        GUI.Label(
            new Rect(35, 217, 170, 20),
            "Peak |i|: "
            + Num(peakI, "F3")
            + " A",
            small
        );

        GUI.Label(
            new Rect(35, 239, 170, 20),
            "Peak |V|: "
            + Num(peakV)
            + " V",
            small
        );

        Fill(
            new Rect(24, 283, 188, 75),
            panel
        );

        GUI.Label(
            new Rect(35, 289, 170, 20),
            "MAGNETIC FORCE",
            section
        );

        Text(
            new Rect(35, 309, 170, 30),
            Num(
                MagneticForce(s),
                "F4") + " N",
            metric,
            teal
        );

        GUI.Label(
            new Rect(35, 337, 170, 18),
            "Ball weight: "
            + Num(M * G, "F4") + " N",
            small
        );

        if (Disturbance > 0)
        {
            Fill(
                new Rect(24, 369, 188, 45),
                panel
            );

            Text(
                new Rect(35, 375, 170, 30),
                "DISTURBANCE ACTIVE",
                small,
                orange
            );
        }
    }

    // =========================================================
    // 17. CSV DATA EXPORT
    // =========================================================

    void ExportCsv()
    {
        try
        {
            string controller =
                lqi ? "LQI" : "PP_Integral";

            string filename =
                "Maglev_"
                + controller + "_"
                + DateTime.Now.ToString(
                    "yyyyMMdd_HHmmss")
                + ".csv";

            string path = Path.Combine(
                Application.persistentDataPath,
                filename
            );

            StringBuilder sb = new StringBuilder();

            sb.AppendLine(
                "time_s,"
                + "position_mm,"
                + "reference_mm,"
                + "measured_mm,"
                + "estimated_mm,"
                + "velocity_mm_s,"
                + "current_A,"
                + "voltage_V,"
                + "estimated_velocity_mm_s,"
                + "estimated_current_A,"
                + "disturbance_N,"
                + "magnetic_force_N,"
                + "acceleration_m_s2,"
                + "tracking_error_mm,"
                + "controller"
            );

            foreach (Sample a in records)
            {
                sb.AppendLine(
                    string.Format(
                        CultureInfo.InvariantCulture,

                        "{0:R},{1:R},{2:R},{3:R},"
                        + "{4:R},{5:R},{6:R},{7:R},"
                        + "{8:R},{9:R},{10:R},{11:R},"
                        + "{12:R},{13:R},{14}",

                        a.t,
                        a.x,
                        a.r,
                        a.ym,
                        a.xhat,
                        a.v,
                        a.i,
                        a.u,
                        a.vhat,
                        a.ihat,
                        a.fd,
                        a.fm,
                        a.acceleration,
                        a.r - a.x,
                        controller
                    )
                );
            }

            File.WriteAllText(
                path,
                sb.ToString()
            );

            status = records.Count >= MaxRecords
                ? "CSV saved. Recording limit reached."
                : "CSV saved. Full path in Unity Console.";

            Debug.Log("Maglev CSV: " + path);
        }
        catch (Exception ex)
        {
            status = "CSV export failed.";
            Debug.LogError(ex.Message);
        }
    }
}
