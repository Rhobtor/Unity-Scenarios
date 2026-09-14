using UnityEngine;
#if UNITY_EDITOR
using UnityEditor;
using UnityEditor.SceneManagement;
#endif

// Put this file anywhere under Assets (NOT in an Editor folder).
// Generates ordinary scene objects in Edit mode. No runtime generation cost.
[DisallowMultipleComponent]
public class DryVegetationGenerator : MonoBehaviour
{
    [Header("Area (metres, centred on this object; world X/Z)")]
    public Vector2 areaSize = new Vector2(12f, 12f);
    [Range(1, 1500)] public int clumpCount = 180;
    public int seed = 12345;
    [Tooltip("Patch size in metres. Larger values create broader bare/vegetated zones.")]
    [Min(0.1f)] public float patchSize = 3f;
    [Range(0f, 0.8f)] public float barePatchThreshold = 0.4f;

    [Header("Ground placement")]
    [Tooltip("Assign ONLY ground/terrain layers. Exclude the robot and vegetation.")]
    public LayerMask groundLayers;
    [Min(0.1f)] public float castAbove = 10f;
    [Min(0.1f)] public float castBelow = 20f;
    [Range(0f, 80f)] public float maxSlope = 40f;
    [Tooltip("Optional: keep vegetation away from the robot start position.")]
    public Transform exclusionCentre;
    [Min(0f)] public float exclusionRadius = 2.5f;

    [Header("Dry stems (simple geometric approximation)")]
    [Range(2, 12)] public int stemsPerClump = 6;
    public Vector2 stemHeight = new Vector2(0.12f, 0.4f);
    [Tooltip("Diameter, not radius. Tune against real point density.")]
    public Vector2 stemDiameter = new Vector2(0.006f, 0.016f);
    [Min(0.01f)] public float clumpRadius = 0.12f;
    [Range(0f, 65f)] public float maxLean = 30f;
    public Material dryGrassMaterial;

    [Header("Sensor detection")]
    [Tooltip("Uses the Vegetation layer. Creates that layer if a free user slot exists.")]
    public bool createColliders = true;
    [Tooltip("Non-trigger colliders work with the supplied sensors, which ignore triggers.")]
    public string vegetationLayerName = "Vegetation";

    [SerializeField, HideInInspector] private GameObject generatedRoot;
    [SerializeField, HideInInspector] private string lastResult = "Nothing generated yet.";
    public string LastResult { get { return lastResult; } }

    void OnDrawGizmosSelected()
    {
        Gizmos.color = new Color(1f, 0.75f, 0.15f, 0.9f);
        Gizmos.DrawWireCube(transform.position, new Vector3(areaSize.x, 0.05f, areaSize.y));
        if (exclusionCentre != null)
        {
            Gizmos.color = Color.cyan;
            Gizmos.DrawWireSphere(exclusionCentre.position, exclusionRadius);
        }
    }

#if UNITY_EDITOR
    [ContextMenu("Generate / Regenerate")]
    public void Generate()
    {
        if (Application.isPlaying) { Debug.LogWarning("Generate in Edit mode.", this); return; }
        if (EditorUtility.IsPersistent(this) || !gameObject.scene.IsValid()) return;
        if (groundLayers.value == 0)
        { Debug.LogWarning("Select Ground Layers first (only your terrain/ground).", this); return; }
        if (areaSize.x <= 0 || areaSize.y <= 0)
        { Debug.LogWarning("Area Size must be positive.", this); return; }
        if (Mathf.Abs(transform.lossyScale.x - 1f) > 0.001f ||
            Mathf.Abs(transform.lossyScale.y - 1f) > 0.001f ||
            Mathf.Abs(transform.lossyScale.z - 1f) > 0.001f)
        { Debug.LogWarning("Use an unscaled generator and parent (scale 1,1,1).", this); return; }

        int layer = GetOrCreateLayer();
        if (layer < 0) return;
        if ((groundLayers.value & (1 << layer)) != 0)
        { Debug.LogWarning("Remove the vegetation layer from Ground Layers.", this); return; }
        Material material = dryGrassMaterial != null ? dryGrassMaterial : GetDefaultMaterial();
        if (material == null) return;

        int count = Mathf.Clamp(clumpCount, 1, 1500);
        int stems = Mathf.Clamp(stemsPerClump, 2, 12);
        if (count * stems > 10000)
        { Debug.LogWarning("Reduce clumps/stems: maximum 10,000 stems per generation.", this); return; }

        Undo.IncrementCurrentGroup();
        int undoGroup = Undo.GetCurrentGroup();
        Undo.SetCurrentGroupName("Generate dry vegetation");
        Undo.RecordObject(this, "Generate dry vegetation");
        if (generatedRoot != null) Undo.DestroyObjectImmediate(generatedRoot);
        generatedRoot = new GameObject("Generated Dry Vegetation");
        generatedRoot.transform.SetParent(transform, false);
        generatedRoot.layer = layer;
        Undo.RegisterCreatedObjectUndo(generatedRoot, "Create vegetation root");
        var random = new System.Random(seed);
        float noiseX = Sample(random, 0f, 10000f);
        float noiseZ = Sample(random, 0f, 10000f);
        int placed = 0;
        bool cancelled = false;
        Physics.SyncTransforms();
        try
        {
            for (int attempt = 0; attempt < count * 30 && placed < count; attempt++)
            {
                if (attempt % 50 == 0 && EditorUtility.DisplayCancelableProgressBar(
                    "Dry vegetation", "Placing clumps: " + placed + " / " + count,
                    (float)placed / count)) { cancelled = true; break; }
                float x = Sample(random, -areaSize.x * 0.5f, areaSize.x * 0.5f);
                float z = Sample(random, -areaSize.y * 0.5f, areaSize.y * 0.5f);
                float patch = Mathf.PerlinNoise(noiseX + x / Mathf.Max(0.1f, patchSize),
                    noiseZ + z / Mathf.Max(0.1f, patchSize));
                if (patch < barePatchThreshold) continue;
                Vector3 candidate = transform.position + new Vector3(x, 0f, z);
                if (exclusionCentre != null)
                {
                    Vector3 delta = candidate - exclusionCentre.position;
                    delta.y = 0f;
                    if (delta.sqrMagnitude < exclusionRadius * exclusionRadius) continue;
                }
                RaycastHit ground;
                if (!FindGround(candidate, out ground)) continue;
                var clump = new GameObject("Clump " + placed.ToString("D4"));
                clump.transform.SetParent(generatedRoot.transform, true);
                clump.transform.position = ground.point;
                clump.layer = layer;
                Undo.RegisterCreatedObjectUndo(clump, "Create clump");
                for (int s = 0; s < stems; s++)
                {
                    float angle = Sample(random, 0f, Mathf.PI * 2f);
                    float radius = Mathf.Sqrt(Sample(random, 0f, 1f)) * Mathf.Max(0.01f, clumpRadius);
                    Vector3 foot = ground.point + new Vector3(Mathf.Cos(angle), 0f, Mathf.Sin(angle)) * radius;
                    RaycastHit stemGround;
                    if (!FindGround(foot, out stemGround)) continue;
                    float height = SampleRange(random, stemHeight, 0.01f);
                    float diameter = SampleRange(random, stemDiameter, 0.001f);
                    Quaternion rotation = Quaternion.Euler(0f, Sample(random, 0f, 360f), 0f) *
                        Quaternion.Euler(Sample(random, 0f, Mathf.Clamp(maxLean, 0f, 65f)), 0f, 0f);
                    Vector3 direction = rotation * Vector3.up;
                    GameObject stem = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                    stem.name = "Dry stem";
                    stem.layer = layer;
                    stem.transform.SetParent(clump.transform, true);
                    stem.transform.position = stemGround.point + direction * (height * 0.5f);
                    stem.transform.rotation = rotation;
                    // Unity cylinder: height 2, diameter 1.
                    stem.transform.localScale = new Vector3(diameter, height * 0.5f, diameter);
                    // Replace default capsule with a tight box: deliberate sparse sensing proxy.
                    DestroyImmediate(stem.GetComponent<Collider>());
                    if (createColliders)
                    {
                        var collider = stem.AddComponent<BoxCollider>();
                        collider.size = new Vector3(1f, 2f, 1f);
                        collider.isTrigger = false;
                    }
                    var renderer = stem.GetComponent<MeshRenderer>();
                    renderer.sharedMaterial = material;
                    renderer.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
                    renderer.receiveShadows = false;
                    Undo.RegisterCreatedObjectUndo(stem, "Create stem");
                }
                placed++;
            }
        }
        finally
        {
            EditorUtility.ClearProgressBar();
            lastResult = placed + " / " + count + " clumps generated" + (cancelled ? " (cancelled)." : ".");
            EditorUtility.SetDirty(this);
            EditorSceneManager.MarkSceneDirty(gameObject.scene);
            Undo.CollapseUndoOperations(undoGroup);
            Physics.SyncTransforms();
        }
        Debug.Log(lastResult + " Save the scene. Include '" + vegetationLayerName +
            "' in both sensor masks. Disable robot/vegetation physical collisions if desired.", this);
    }

    bool FindGround(Vector3 at, out RaycastHit hit)
    {
        return Physics.Raycast(new Vector3(at.x, transform.position.y + Mathf.Max(0.1f, castAbove), at.z),
            Vector3.down, out hit, Mathf.Max(0.1f, castAbove) + Mathf.Max(0.1f, castBelow),
            groundLayers, QueryTriggerInteraction.Ignore) &&
            Vector3.Angle(hit.normal, Vector3.up) <= maxSlope;
    }

    [ContextMenu("Clear Generated Vegetation")]
    public void ClearGenerated()
    {
        if (Application.isPlaying || generatedRoot == null) return;
        Undo.IncrementCurrentGroup();
        int group = Undo.GetCurrentGroup();
        Undo.SetCurrentGroupName("Clear dry vegetation");
        Undo.RecordObject(this, "Clear dry vegetation");
        Undo.DestroyObjectImmediate(generatedRoot);
        generatedRoot = null;
        lastResult = "Generated vegetation cleared.";
        EditorUtility.SetDirty(this);
        EditorSceneManager.MarkSceneDirty(gameObject.scene);
        Undo.CollapseUndoOperations(group);
    }

    int GetOrCreateLayer()
    {
        if (string.IsNullOrWhiteSpace(vegetationLayerName)) vegetationLayerName = "Vegetation";
        int existing = LayerMask.NameToLayer(vegetationLayerName);
        if (existing >= 0) return existing;
        var assets = AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/TagManager.asset");
        if (assets.Length == 0) return -1;
        var manager = new SerializedObject(assets[0]);
        var layers = manager.FindProperty("layers");
        for (int i = 8; i < layers.arraySize; i++)
        {
            var slot = layers.GetArrayElementAtIndex(i);
            if (!string.IsNullOrEmpty(slot.stringValue)) continue;
            slot.stringValue = vegetationLayerName;
            manager.ApplyModifiedProperties();
            return i;
        }
        Debug.LogError("No free user layer. Assign an existing vegetation layer name.", this);
        return -1;
    }

    Material GetDefaultMaterial()
    {
        const string folder = "Assets/DryVegetationGenerated";
        if (!AssetDatabase.IsValidFolder(folder)) AssetDatabase.CreateFolder("Assets", "DryVegetationGenerated");
        string path = folder + "/DryStraw.mat";
        Material mat = AssetDatabase.LoadAssetAtPath<Material>(path);
        if (mat != null) return mat;
        var pipeline = UnityEngine.Rendering.GraphicsSettings.currentRenderPipeline;
        string pipelineName = pipeline == null ? "" : pipeline.GetType().Name;
        string shaderName = pipelineName.Contains("HDRender") ? "HDRP/Lit" :
            (pipeline != null ? "Universal Render Pipeline/Lit" : "Standard");
        Shader shader = Shader.Find(shaderName);
        if (shader == null)
        { Debug.LogError("Assign Dry Grass Material for your render pipeline.", this); return null; }
        mat = new Material(shader);
        Color straw = new Color(0.55f, 0.43f, 0.23f, 1f);
        if (mat.HasProperty("_BaseColor")) mat.SetColor("_BaseColor", straw);
        if (mat.HasProperty("_Color")) mat.SetColor("_Color", straw);
        if (mat.HasProperty("_Smoothness")) mat.SetFloat("_Smoothness", 0f);
        if (mat.HasProperty("_Glossiness")) mat.SetFloat("_Glossiness", 0f);
        mat.enableInstancing = true;
        AssetDatabase.CreateAsset(mat, path);
        AssetDatabase.SaveAssets();
        return mat;
    }

    static float Sample(System.Random random, float min, float max)
    { return Mathf.Lerp(min, max, (float)random.NextDouble()); }
    static float SampleRange(System.Random random, Vector2 range, float minimum)
    { return Sample(random, Mathf.Max(minimum, Mathf.Min(range.x, range.y)),
        Mathf.Max(minimum, Mathf.Max(range.x, range.y))); }
#endif
}

#if UNITY_EDITOR
[CustomEditor(typeof(DryVegetationGenerator))]
public class DryVegetationGeneratorInspector : Editor
{
    public override void OnInspectorGUI()
    {
        DrawDefaultInspector();
        var generator = (DryVegetationGenerator)target;
        EditorGUILayout.Space();
        EditorGUILayout.HelpBox("Ground Layers: select only the ground. Generate creates sparse non-trigger " +
            "colliders on the vegetation layer. Include that layer in both sensor masks. " +
            "For soft grass, disable robot/vegetation collisions in Physics settings. " +
            "Only this component's generated root is replaced or cleared. Ctrl+Z undoes generation.", MessageType.Info);
        using (new EditorGUI.DisabledScope(Application.isPlaying || EditorUtility.IsPersistent(target)))
        {
            if (GUILayout.Button("Generate / Regenerate", GUILayout.Height(32))) generator.Generate();
            if (GUILayout.Button("Clear Generated Vegetation")) generator.ClearGenerated();
        }
        EditorGUILayout.LabelField(generator.LastResult, EditorStyles.wordWrappedLabel);
    }
}
#endif