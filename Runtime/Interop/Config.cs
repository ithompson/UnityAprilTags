namespace Yann.UnityApriltags.Interop
{
    static class Config
    {
#if UNITY_EDITOR || !UNITY_IOS
        public const string LibraryName = "UnityAprilTags";
#else
        public const string LibraryName = "__Internal";
#endif
    }
}