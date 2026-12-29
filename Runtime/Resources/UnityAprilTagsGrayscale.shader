// Blit source -> single-channel luminance for the AprilTag detector. Output is
// gamma encoded (like a camera image) whatever the project's colour space.
Shader "Hidden/UnityAprilTags/Grayscale"
{
    Properties
    {
        _MainTex ("Source", 2D) = "white" {}
    }
    SubShader
    {
        Cull Off ZWrite Off ZTest Always
        Pass
        {
            CGPROGRAM
            #pragma vertex vert_img
            #pragma fragment frag
            #include "UnityCG.cginc"

            sampler2D _MainTex;

            half4 frag(v2f_img i) : SV_Target
            {
                half3 c = tex2D(_MainTex, i.uv).rgb;
            #ifndef UNITY_COLORSPACE_GAMMA
                c = LinearToGammaSpace(c);
            #endif
                half y = dot(c, half3(0.299, 0.587, 0.114));
                return half4(y, y, y, 1);
            }
            ENDCG
        }
    }
    Fallback Off
}
