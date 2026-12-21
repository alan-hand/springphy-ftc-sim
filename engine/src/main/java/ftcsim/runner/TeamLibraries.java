package ftcsim.runner;

import java.io.DataInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.TreeSet;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.zip.ZipEntry;
import java.util.zip.ZipFile;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

/**
 * The third-party libraries a team's TeamCode uses (Pedro Pathing, Road Runner, FTCLib...), so the
 * simulator compiles and runs TeamCode with them as the robot's build does. They come from the
 * project's own Gradle files, {@code build.dependencies.gradle} and {@code TeamCode/build.gradle}:
 * their {@code implementation} and {@code api} dependencies are found in the repositories those
 * files list (Maven Central, Google's, and {@code maven { url ... }} ones) with the libraries they
 * need in turn ({@link MavenResolver}), and kept in a cache. Jars, AARs or folders of them given
 * with {@code libs=} or {@code --libs} are added as they are.
 *
 * <p>The FTC SDK's own artifacts are the simulator's, and Android's libraries ({@code androidx...})
 * run only on the robot: neither is downloaded, and the second is said. A library class that uses
 * what neither the simulator nor the libraries have (a part of Android or of the Robot Controller
 * app, a hardware driver the simulator doesn't model) can't run here; the rest of its library can.
 * A TeamCode file that uses such a class is set aside with that reason ({@link Resolution#unusable}).
 */
public final class TeamLibraries {

    /** Repositories Gradle knows by name. */
    static final String MAVEN_CENTRAL = "https://repo.maven.apache.org/maven2/";
    static final String GOOGLE = "https://dl.google.com/dl/android/maven2/";

    /** A library that isn't used, and why. */
    public record LeftOut(String library, String reason) {
    }

    /**
     * What the libraries came to: the jars TeamCode compiles and runs with; the libraries used, as
     * {@code group:artifact:version}; those left out and why; what went wrong (a library that
     * couldn't be downloaded, a line that couldn't be read); the library classes that can't run
     * in the simulator and why (internal names, a/b/C); and each library class's library.
     */
    public record Resolution(List<Path> jars, List<String> used, List<LeftOut> leftOut, List<String> problems,
                             Map<String, String> unusable, Map<String, String> libraryOf) {
        static final Resolution NONE = new Resolution(List.of(), List.of(), List.of(), List.of(), Map.of(), Map.of());

        /** One line for the build's message: how many libraries, and how many left out. */
        public String summary() {
            if (used.isEmpty() && leftOut.isEmpty() && problems.isEmpty()) return "";
            StringBuilder sb = new StringBuilder();
            sb.append(used.size()).append(used.size() == 1 ? " library" : " libraries");
            if (!leftOut.isEmpty()) sb.append(", ").append(leftOut.size()).append(" left out");
            if (!problems.isEmpty()) sb.append(", ").append(problems.size()).append(problems.size() == 1 ? " problem" : " problems");
            return sb.toString();
        }

        /**
         * Why a compiled TeamCode class can't run here, from the classes it uses ({@link #classUse}):
         * the first library class it uses that can't, or null if it can.
         */
        public String whyUnusable(Set<String> uses) {
            for (String c : new TreeSet<>(uses)) {
                String why = unusable.get(c);
                if (why != null) return "uses " + javaName(c) + " (" + libraryOf.get(c) + "), which " + why;
            }
            return null;
        }
    }

    /** Group prefixes of Android's own libraries, which need an Android device. */
    private static final List<String> ANDROID_GROUPS = List.of("androidx.", "android.", "com.android.", "com.google.android.");
    /**
     * Packages of Android and of the FTC SDK and Robot Controller app: a library may use only the
     * classes of these that the simulator has. Classes of other packages come from the libraries.
     */
    private static final List<String> PLATFORM_PACKAGES = List.of("android/", "androidx/", "dalvik/", "com/qualcomm/",
            "org/firstinspires/", "com/google/android/");

    private final Path project;
    private final List<Path> extra;
    private final Path cache;
    private final List<String> defaultRepositories;
    private String resolvedFingerprint;
    private Resolution resolved = Resolution.NONE;

    /**
     * @param project an FtcRobotController project (the folder with TeamCode), or null
     * @param extra   jars, AARs and folders of them to add, as {@code libs=} gives them
     * @param cache   where downloaded libraries are kept
     */
    public TeamLibraries(Path project, List<Path> extra, Path cache) {
        this(project, extra, cache, List.of());
    }

    /** As above, with {@code defaultRepositories} tried after the project's own (for tests: a local one). */
    TeamLibraries(Path project, List<Path> extra, Path cache, List<String> defaultRepositories) {
        this.project = project;
        this.extra = List.copyOf(extra);
        this.cache = cache;
        this.defaultRepositories = defaultRepositories;
    }

    /** The Gradle files the libraries are read from (those that exist). */
    public List<Path> gradleFiles() {
        List<Path> out = new ArrayList<>();
        if (project == null) return out;
        for (String f : new String[]{"build.dependencies.gradle", "build.dependencies.gradle.kts", "TeamCode/build.gradle",
                "TeamCode/build.gradle.kts", "build.gradle", "build.gradle.kts"}) {
            Path p = project.resolve(f);
            if (Files.isRegularFile(p)) out.add(p);
        }
        return out;
    }

    /** Changes when a Gradle file or a {@code libs=} file changes, so the build runs again. */
    public String fingerprint() {
        StringBuilder sb = new StringBuilder();
        List<Path> files = new ArrayList<>(gradleFiles());
        for (Path e : extra) {
            files.add(e);
            if (Files.isDirectory(e)) {
                try (var s = Files.list(e)) {
                    s.sorted().forEach(files::add);
                } catch (IOException ignored) {
                    // gone: the fingerprint changes anyway
                }
            }
        }
        for (Path p : files) {
            try {
                sb.append(p).append(':').append(Files.getLastModifiedTime(p).toMillis()).append(':').append(Files.size(p)).append(';');
            } catch (IOException ignored) {
                sb.append(p).append(":gone;");
            }
        }
        return sb.toString();
    }

    /** The libraries, resolved again only when the Gradle files or the {@code libs=} files changed. */
    public synchronized Resolution resolve() {
        String now = fingerprint();
        if (now.equals(resolvedFingerprint)) return resolved;
        resolved = resolveNow();
        resolvedFingerprint = now;
        return resolved;
    }

    private Resolution resolveNow() {
        List<String> problems = new ArrayList<>();
        List<String> used = new ArrayList<>();
        List<LeftOut> leftOut = new ArrayList<>();
        // Library -> its jars, in classpath order.
        Map<String, List<Path>> libraries = new LinkedHashMap<>();

        for (Path e : extra) {
            try {
                for (Path jar : explicitJars(e)) libraries.put(jar.getFileName().toString(), List.of(jar));
            } catch (IOException ex) {
                problems.add("libs " + e + ": " + ex.getMessage());
            }
        }

        GradleDependencies gradle = GradleDependencies.read(gradleFiles());
        problems.addAll(gradle.problems());
        if (!gradle.dependencies().isEmpty()) {
            List<String> repos = new ArrayList<>(gradle.repositories());
            for (String r : defaultRepositories) if (!repos.contains(r)) repos.add(r);
            MavenResolver resolver = new MavenResolver(repos, cache, TeamLibraries::notFetched);
            List<MavenResolver.Coordinates> roots = new ArrayList<>();
            for (String d : gradle.dependencies()) roots.add(MavenResolver.Coordinates.parse(d));
            MavenResolver.Result r = resolver.resolve(roots);
            for (MavenResolver.Artifact a : r.artifacts()) libraries.put(a.coordinates().toString(), a.jars());
            for (MavenResolver.Excluded x : r.excluded()) {
                // The SDK's own artifacts are the simulator's: nothing to say about them.
                if (x.reason().startsWith(PROVIDED)) continue;
                leftOut.add(new LeftOut(x.coordinates().toString(), x.reason()));
            }
            problems.addAll(r.problems());
        }

        // A library class that uses a class neither the simulator nor any library has (a part of
        // Android or of the Robot Controller app, a hardware driver the simulator doesn't model, a
        // library that couldn't be had), or that uses such a class, can't run here. The rest of its
        // library can: the JVM links classes only when they are first used, as Android does.
        Map<String, ClassScan> scans = new LinkedHashMap<>();
        Map<String, String> libraryOf = new java.util.HashMap<>();
        for (Map.Entry<String, List<Path>> e : libraries.entrySet()) {
            try {
                ClassScan scan = ClassScan.of(e.getValue());
                scans.put(e.getKey(), scan);
                for (String c : scan.classes().keySet()) libraryOf.putIfAbsent(c, e.getKey());
            } catch (IOException ex) {
                problems.add(e.getKey() + ": unreadable jar: " + ex.getMessage());
            }
        }
        Map<String, String> unusable = unusableClasses(scans, libraryOf);

        List<Path> jars = new ArrayList<>();
        for (Map.Entry<String, List<Path>> e : libraries.entrySet()) {
            if (!scans.containsKey(e.getKey())) continue;
            used.add(e.getKey());
            jars.addAll(e.getValue());
        }
        return new Resolution(jars, used, leftOut, problems, unusable, libraryOf);
    }

    /**
     * The library classes that can't run in the simulator, to why: the class nothing has that they
     * use, directly or through other library classes.
     */
    private static Map<String, String> unusableClasses(Map<String, ClassScan> scans, Map<String, String> libraryOf) {
        ClassLoader simulator = OpMode.class.getClassLoader();
        Map<String, Boolean> simulatorHas = new java.util.HashMap<>();
        Map<String, String> unusable = new java.util.HashMap<>();
        // Users of each class, to spread "can't run" from a class to the classes that use it.
        Map<String, List<String>> users = new java.util.HashMap<>();
        java.util.ArrayDeque<String> queue = new java.util.ArrayDeque<>();
        for (ClassScan scan : scans.values()) {
            for (Map.Entry<String, Set<String>> e : scan.classes().entrySet()) {
                for (String ref : e.getValue()) {
                    if (libraryOf.containsKey(ref)) {
                        users.computeIfAbsent(ref, k -> new ArrayList<>()).add(e.getKey());
                    } else if (!simulatorHas.computeIfAbsent(ref, r -> simulator.getResource(r + ".class") != null)) {
                        if (!unusable.containsKey(e.getKey())) {
                            unusable.put(e.getKey(), "needs " + javaName(ref) + ", which " + (PLATFORM_PACKAGES.stream().anyMatch(ref::startsWith)
                                    ? "is a part of Android or of the Robot Controller app that the simulator doesn't have"
                                    : "neither the simulator nor the team's libraries have"));
                            queue.add(e.getKey());
                        }
                    }
                }
            }
        }
        while (!queue.isEmpty()) {
            String c = queue.poll();
            for (String user : users.getOrDefault(c, List.of())) {
                if (unusable.containsKey(user)) continue;
                unusable.put(user, unusable.get(c));   // (the class that is missing, not the whole chain)
                queue.add(user);
            }
        }
        return unusable;
    }

    static String javaName(String internalName) {
        return internalName.replace('/', '.').replace('$', '.');
    }

    private static final String PROVIDED = "the simulator provides";

    /** Why a dependency isn't downloaded: the FTC SDK, or Android's own libraries. Null to download it. */
    static String notFetched(MavenResolver.Coordinates c) {
        if (c.group().equals("org.firstinspires.ftc")) return PROVIDED + " the FTC SDK (" + c.artifact() + ")";
        for (String g : ANDROID_GROUPS) {
            if ((c.group() + ".").startsWith(g)) return "an Android library: it runs only on the robot's Android device";
        }
        return null;
    }

    /** {@code libs=} entries: a jar, an AAR (its classes), or a folder of them. */
    private List<Path> explicitJars(Path e) throws IOException {
        List<Path> out = new ArrayList<>();
        List<Path> files = new ArrayList<>();
        if (Files.isDirectory(e)) {
            try (var s = Files.list(e)) {
                s.filter(Files::isRegularFile).sorted().forEach(files::add);
            }
        } else if (Files.isRegularFile(e)) {
            files.add(e);
        } else {
            throw new IOException("no such file or folder");
        }
        for (Path f : files) {
            String n = f.getFileName().toString().toLowerCase(Locale.ROOT);
            if (n.endsWith(".jar")) {
                out.add(f);
            } else if (n.endsWith(".aar")) {
                // Extracted into the cache, not next to the team's file.
                Path copy = cache.resolve("libs").resolve(Integer.toHexString(f.toAbsolutePath().toString().hashCode()))
                        .resolve(f.getFileName().toString());
                if (!Files.isRegularFile(copy) || Files.getLastModifiedTime(copy).compareTo(Files.getLastModifiedTime(f)) < 0) {
                    Files.createDirectories(copy.getParent());
                    Files.copy(f, copy, java.nio.file.StandardCopyOption.REPLACE_EXISTING);
                }
                out.addAll(MavenResolver.aarJars(copy));
            } else if (!Files.isDirectory(e)) {
                throw new IOException("not a .jar or an .aar");
            }
        }
        return out;
    }

    // ---- Gradle files --------------------------------------------------------------------------------

    /**
     * The repositories and dependencies of Gradle build files, read as text (the build isn't run):
     * {@code implementation 'g:a:v'} and {@code api}, in Groovy or Kotlin script, and the
     * repositories {@code mavenCentral()}, {@code google()}, {@code mavenLocal()} and
     * {@code maven { url ... }}. Dependencies a robot build doesn't compile TeamCode with (test,
     * annotation processors) and {@code project(...)} ones are not read.
     */
    record GradleDependencies(List<String> repositories, List<String> dependencies, List<String> problems) {
        private static final Pattern DEPENDENCY = Pattern.compile(
                "(?m)^\\s*(implementation|api|compileOnly|runtimeOnly)\\b\\s*\\(?\\s*(.*?)\\s*\\)?\\s*$");
        private static final Pattern GAV = Pattern.compile("^[\"']([^\"'@]+?)(@[\\w.]+)?[\"']$");
        private static final Pattern MAP_NOTATION = Pattern.compile(
                "group\\s*[:=]\\s*[\"']([^\"']+)[\"']\\s*,\\s*name\\s*[:=]\\s*[\"']([^\"']+)[\"']\\s*,\\s*version\\s*[:=]\\s*[\"']([^\"']+)[\"']");
        private static final Pattern MAVEN_URL = Pattern.compile(
                "maven\\s*(?:\\(\\s*[\"']([^\"']+)[\"']\\s*\\)|\\{[^}]*?url\\s*(?:=)?\\s*(?:uri\\s*\\(\\s*)?[\"']([^\"']+)[\"'])");
        private static final Pattern NAMED_REPO = Pattern.compile("\\b(mavenCentral|google|mavenLocal|jcenter)\\s*\\(\\s*\\)");

        static GradleDependencies read(List<Path> files) {
            Set<String> repos = new LinkedHashSet<>();
            Set<String> deps = new LinkedHashSet<>();
            List<String> problems = new ArrayList<>();
            for (Path f : files) {
                String text;
                try {
                    text = withoutComments(Files.readString(f, StandardCharsets.UTF_8));
                } catch (IOException e) {
                    problems.add(f + ": " + e.getMessage());
                    continue;
                }
                List<int[]> repoSpans = new ArrayList<>();
                Matcher named = NAMED_REPO.matcher(text);
                Matcher url = MAVEN_URL.matcher(text);
                Map<Integer, String> found = new java.util.TreeMap<>();
                while (named.find()) {
                    String r = switch (named.group(1)) {
                        case "mavenCentral" -> MAVEN_CENTRAL;
                        case "google" -> GOOGLE;
                        case "jcenter" -> "https://jcenter.bintray.com/";
                        default -> Path.of(System.getProperty("user.home"), ".m2", "repository").toUri().toString();
                    };
                    found.put(named.start(), r);
                }
                while (url.find()) {
                    String u = url.group(1) != null ? url.group(1) : url.group(2);
                    if (!u.contains("://") && !u.startsWith("file:")) u = f.getParent().resolve(u).toUri().toString();
                    found.put(url.start(), u.endsWith("/") ? u : u + "/");
                }
                repos.addAll(found.values());
                // Only the files that hold TeamCode's dependencies: the root build.gradle's are the
                // build's own (the Android Gradle plugin).
                String name = f.getFileName().toString();
                boolean dependencyFile = name.startsWith("build.dependencies") || f.getParent().getFileName().toString().equals("TeamCode");
                if (!dependencyFile) continue;
                Matcher d = DEPENDENCY.matcher(dependenciesBlocks(text));
                while (d.find()) {
                    String arg = d.group(2).trim();
                    if (arg.startsWith("project(") || arg.startsWith("project ") || arg.startsWith("fileTree") || arg.startsWith("files(")) continue;
                    Matcher g = GAV.matcher(arg);
                    Matcher m = MAP_NOTATION.matcher(arg);
                    if (g.matches() && g.group(1).split(":").length >= 3) {
                        String[] p = g.group(1).split(":");
                        deps.add(p[0] + ":" + p[1] + ":" + p[2]);
                    } else if (m.find()) {
                        deps.add(m.group(1) + ":" + m.group(2) + ":" + m.group(3));
                    } else {
                        problems.add(f.getFileName() + ": can't read the dependency " + d.group(1) + " " + arg
                                + " (only 'group:artifact:version' is read; add its jar with libs=)");
                    }
                }
            }
            if (repos.isEmpty()) repos.add(MAVEN_CENTRAL);
            return new GradleDependencies(new ArrayList<>(repos), new ArrayList<>(deps), problems);
        }

        /** The text without its comments, leaving strings (a repository's https://... URL) as they are. */
        static String withoutComments(String text) {
            StringBuilder out = new StringBuilder(text.length());
            char quote = 0;
            for (int i = 0; i < text.length(); i++) {
                char c = text.charAt(i);
                if (quote != 0) {
                    out.append(c);
                    if (c == '\\' && i + 1 < text.length()) out.append(text.charAt(++i));
                    else if (c == quote || c == '\n') quote = 0;
                } else if (c == '"' || c == '\'') {
                    quote = c;
                    out.append(c);
                } else if (text.startsWith("//", i)) {
                    while (i < text.length() && text.charAt(i) != '\n') i++;
                    out.append('\n');
                } else if (text.startsWith("/*", i)) {
                    int end = text.indexOf("*/", i + 2);
                    i = end < 0 ? text.length() : end + 1;
                    out.append(' ');
                } else {
                    out.append(c);
                }
            }
            return out.toString();
        }

        /** The text of the {@code dependencies { }} blocks (not {@code buildscript}'s). */
        private static String dependenciesBlocks(String text) {
            StringBuilder out = new StringBuilder();
            Matcher m = Pattern.compile("\\bdependencies\\s*\\{").matcher(text);
            int from = 0;
            while (m.find(from)) {
                int depth = 1, i = m.end();
                while (i < text.length() && depth > 0) {
                    char c = text.charAt(i++);
                    if (c == '{') depth++;
                    else if (c == '}') depth--;
                }
                // A dependencies block inside buildscript { } holds the build's plugins.
                String before = text.substring(0, m.start());
                int bs = before.lastIndexOf("buildscript");
                boolean inBuildscript = bs >= 0 && depthAt(text, bs, m.start()) > 0;
                if (!inBuildscript) out.append(text, m.end(), Math.max(m.end(), i - 1)).append('\n');
                from = i;
            }
            return out.toString();
        }

        /** How many braces opened after {@code from} are still open at {@code to}. */
        private static int depthAt(String text, int from, int to) {
            int depth = 0;
            for (int i = from; i < to; i++) {
                if (text.charAt(i) == '{') depth++;
                else if (text.charAt(i) == '}') depth--;
            }
            return depth;
        }
    }

    // ---- class files ---------------------------------------------------------------------------------

    /** The classes some jars define, each with the classes its code uses (internal names, a/b/C). */
    record ClassScan(Map<String, Set<String>> classes) {
        static ClassScan of(List<Path> jars) throws IOException {
            Map<String, Set<String>> classes = new LinkedHashMap<>();
            for (Path jar : jars) {
                try (ZipFile zip = new ZipFile(jar.toFile())) {
                    for (ZipEntry e : java.util.Collections.list(zip.entries())) {
                        String n = e.getName();
                        if (!n.endsWith(".class") || n.startsWith("META-INF/") || n.endsWith("module-info.class")) continue;
                        try (InputStream in = zip.getInputStream(e)) {
                            ClassInfo info = ClassInfo.read(in, false);
                            if (info != null) classes.putIfAbsent(info.name(), info.uses());
                        }
                    }
                }
            }
            return new ClassScan(classes);
        }
    }

    /** A compiled TeamCode class: its name (a/b/C), the source file it is from, and the classes it uses. */
    public record ClassUse(String name, String sourceFile, Set<String> uses) {
    }

    /**
     * What a compiled TeamCode class uses: see {@link ClassInfo#read}, with the types of its fields
     * and methods, so a file whose method returns a class that can't run here is set aside too.
     */
    public static ClassUse classUse(Path classFile) throws IOException {
        try (InputStream in = Files.newInputStream(classFile)) {
            ClassInfo info = ClassInfo.read(in, true);
            return info == null ? new ClassUse("", null, Set.of()) : new ClassUse(info.name(), info.sourceFile(), info.uses());
        }
    }

    /** A class file's name, source file name, and the other classes it uses. */
    record ClassInfo(String name, String sourceFile, Set<String> uses) {
        private static final Pattern DESCRIPTOR_CLASS = Pattern.compile("L([\\w/$]+);");

        /**
         * Reads a class file. The classes it uses are those its constant pool names: the ones its
         * code loads, creates, casts to or calls, and its superclass and interfaces. With
         * {@code signatures}, also the types of its fields and of its methods' parameters and
         * results. (Annotations a class is only marked with, such as Android's @SuppressLint, are
         * not loaded when it runs, and aren't counted.) Null if it isn't a class file.
         */
        static ClassInfo read(InputStream raw, boolean signatures) throws IOException {
            DataInputStream in = new DataInputStream(new java.io.BufferedInputStream(raw));
            if (in.readInt() != 0xCAFEBABE) return null;
            in.readUnsignedShort();
            in.readUnsignedShort();
            int count = in.readUnsignedShort();
            String[] utf8 = new String[count];
            int[] classNameIndex = new int[count];
            for (int i = 1; i < count; i++) {
                int tag = in.readUnsignedByte();
                switch (tag) {
                    case 1 -> utf8[i] = in.readUTF();
                    case 7 -> classNameIndex[i] = in.readUnsignedShort();
                    case 8, 16, 19, 20 -> in.readUnsignedShort();
                    case 15 -> in.skipNBytes(3);
                    case 3, 4, 9, 10, 11, 12, 17, 18 -> in.skipNBytes(4);
                    case 5, 6 -> {
                        in.skipNBytes(8);
                        i++;   // longs and doubles take two entries
                    }
                    default -> throw new IOException("unknown constant pool tag " + tag);
                }
            }
            Set<String> uses = new TreeSet<>();
            for (int i = 1; i < count; i++) {
                if (classNameIndex[i] == 0 || utf8[classNameIndex[i]] == null) continue;
                String name = utf8[classNameIndex[i]];
                if (name.startsWith("[")) {
                    Matcher m = DESCRIPTOR_CLASS.matcher(name);
                    if (m.find()) uses.add(m.group(1));   // (an array of primitives uses no class)
                } else {
                    uses.add(name);
                }
            }
            in.readUnsignedShort();   // access flags
            String name = utf8[classNameIndex[in.readUnsignedShort()]];
            in.readUnsignedShort();   // superclass (in the constant pool)
            in.skipNBytes(2L * in.readUnsignedShort());   // interfaces (in the constant pool)
            for (int member = 0; member < 2; member++) {   // fields, then methods
                int n = in.readUnsignedShort();
                for (int i = 0; i < n; i++) {
                    in.readUnsignedShort();
                    in.readUnsignedShort();
                    String descriptor = utf8[in.readUnsignedShort()];
                    if (signatures && descriptor != null) {
                        Matcher m = DESCRIPTOR_CLASS.matcher(descriptor);
                        while (m.find()) uses.add(m.group(1));
                    }
                    skipAttributes(in);
                }
            }
            String sourceFile = null;
            int attributes = in.readUnsignedShort();
            for (int i = 0; i < attributes; i++) {
                String attribute = utf8[in.readUnsignedShort()];
                int length = in.readInt();
                if ("SourceFile".equals(attribute) && length == 2) {
                    sourceFile = utf8[in.readUnsignedShort()];
                } else {
                    in.skipNBytes(length);
                }
            }
            uses.remove(name);
            return new ClassInfo(name, sourceFile, uses);
        }

        private static void skipAttributes(DataInputStream in) throws IOException {
            int n = in.readUnsignedShort();
            for (int i = 0; i < n; i++) {
                in.readUnsignedShort();
                in.skipNBytes(in.readInt() & 0xFFFFFFFFL);
            }
        }
    }
}
