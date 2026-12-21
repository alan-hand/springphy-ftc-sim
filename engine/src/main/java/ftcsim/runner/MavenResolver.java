package ftcsim.runner;

import java.io.IOException;
import java.io.InputStream;
import java.net.URI;
import java.net.http.HttpClient;
import java.net.http.HttpRequest;
import java.net.http.HttpResponse;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.time.Duration;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.function.Function;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.zip.ZipEntry;
import java.util.zip.ZipFile;

import javax.xml.parsers.DocumentBuilderFactory;

import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.Node;

/**
 * Finds a team's libraries and the libraries they need in Maven repositories, as Gradle does for
 * the robot's build: each artifact's POM (with its parents, properties and dependency management),
 * its compile and runtime dependencies (not test, provided or optional ones, and not what an
 * exclusion leaves out), the highest version asked for when two are, and the jar, or an Android
 * library's (AAR's) classes.jar and the jars in its libs/. Everything downloaded is kept in a cache
 * folder laid out as a Maven repository, so the next start needs no network.
 */
public final class MavenResolver {

    /** A library: group, artifact and version. */
    public record Coordinates(String group, String artifact, String version) {
        public static Coordinates parse(String gav) {
            String[] p = gav.split(":");
            if (p.length < 3 || p[0].isBlank() || p[1].isBlank() || p[2].isBlank()) {
                throw new IllegalArgumentException("not group:artifact:version: " + gav);
            }
            return new Coordinates(p[0].trim(), p[1].trim(), p[2].trim());
        }

        String key() {
            return group + ":" + artifact;
        }

        @Override
        public String toString() {
            return group + ":" + artifact + ":" + version;
        }
    }

    /** A library that was found: its coordinates, the jars of its classes (none for a POM-only one) and what asked for it. */
    public record Artifact(Coordinates coordinates, List<Path> jars, String via) {
    }

    /** A dependency that is not used, and why. */
    public record Excluded(Coordinates coordinates, String reason, String via) {
    }

    public record Result(List<Artifact> artifacts, List<Excluded> excluded, List<String> problems) {
    }

    /**
     * Says why a dependency must not be fetched (it is the FTC SDK the simulator provides, or
     * Android), or null to fetch it.
     */
    public interface Filter extends Function<Coordinates, String> {
    }

    private static final Pattern PROPERTY = Pattern.compile("\\$\\{([^}]+)}");

    private final List<String> repositories;
    private final Path cache;
    private final Filter filter;
    private HttpClient http;

    /**
     * @param repositories base URLs (https:, http: or file:), tried in order, as Gradle tries a
     *                     project's repositories
     * @param cache        where downloads are kept, as a Maven repository
     */
    public MavenResolver(List<String> repositories, Path cache, Filter filter) {
        List<String> repos = new ArrayList<>();
        for (String r : repositories) repos.add(r.endsWith("/") ? r : r + "/");
        this.repositories = repos;
        this.cache = cache;
        this.filter = filter;
    }

    /** The libraries {@code roots} need, theirs included, in the order they were found. */
    public Result resolve(List<Coordinates> roots) {
        Set<String> problems = new LinkedHashSet<>();
        Map<String, Excluded> excluded = new LinkedHashMap<>();
        // Gradle's rule: when two libraries ask for different versions of one, the highest wins.
        // A library first met at a lower version is revisited at the higher one; what only the
        // lower version needed is dropped by the second walk below.
        Map<String, String> chosen = new HashMap<>();
        Deque<Edge> queue = new ArrayDeque<>();
        for (Coordinates c : roots) queue.add(new Edge(c, Set.of(), "your build.gradle"));
        while (!queue.isEmpty()) {
            Edge e = queue.poll();
            Coordinates c = e.coordinates;
            String why = filter.apply(c);
            if (why != null) {
                excluded.putIfAbsent(c.key(), new Excluded(c, why, e.via));
                continue;
            }
            String had = chosen.get(c.key());
            if (had != null && compareVersions(c.version(), had) <= 0) continue;
            chosen.put(c.key(), c.version());
            Pom pom;
            try {
                pom = pom(c);
            } catch (IOException | RuntimeException ex) {
                problems.add(c + " (needed by " + e.via + "): " + ex.getMessage());
                continue;
            }
            for (Dependency d : pom.dependencies) {
                if (!d.followed() || excludedBy(e.exclusions, d.coordinates)) continue;
                Set<String> exclusions = new LinkedHashSet<>(e.exclusions);
                exclusions.addAll(d.exclusions);
                queue.add(new Edge(d.coordinates, exclusions, c.toString()));
            }
        }

        // The libraries the chosen versions need, from the roots: their jars.
        List<Artifact> artifacts = new ArrayList<>();
        Set<String> seen = new LinkedHashSet<>();
        queue.clear();
        for (Coordinates c : roots) queue.add(new Edge(c, Set.of(), "your build.gradle"));
        while (!queue.isEmpty()) {
            Edge e = queue.poll();
            Coordinates c = e.coordinates;
            String version = chosen.get(c.key());
            if (version == null || !seen.add(c.key())) continue;
            Coordinates at = new Coordinates(c.group(), c.artifact(), version);
            Pom pom;
            try {
                pom = pom(at);
                artifacts.add(new Artifact(at, jars(at, pom.packaging), e.via));
            } catch (IOException | RuntimeException ex) {
                problems.add(at + " (needed by " + e.via + "): " + ex.getMessage());
                continue;
            }
            for (Dependency d : pom.dependencies) {
                if (!d.followed() || excludedBy(e.exclusions, d.coordinates)) continue;
                Set<String> exclusions = new LinkedHashSet<>(e.exclusions);
                exclusions.addAll(d.exclusions);
                queue.add(new Edge(d.coordinates, exclusions, at.toString()));
            }
        }
        return new Result(artifacts, new ArrayList<>(excluded.values()), new ArrayList<>(problems));
    }

    private record Edge(Coordinates coordinates, Set<String> exclusions, String via) {
    }

    private static boolean excludedBy(Set<String> exclusions, Coordinates c) {
        return exclusions.contains(c.key()) || exclusions.contains(c.group() + ":*") || exclusions.contains("*:" + c.artifact())
                || exclusions.contains("*:*");
    }

    // ---- POMs ----------------------------------------------------------------------------------

    private record Dependency(Coordinates coordinates, String scope, boolean optional, String type, Set<String> exclusions) {
        /** What Gradle puts on the classpaths of a library that depends on it. */
        boolean followed() {
            return !optional && (scope.equals("compile") || scope.equals("runtime")) && !type.equals("pom");
        }
    }

    private static final class Pom {
        String packaging = "jar";
        final List<Dependency> dependencies = new ArrayList<>();
    }

    /** POM files already read, with their parents' settings applied. */
    private final Map<String, Pom> poms = new HashMap<>();

    private Pom pom(Coordinates c) throws IOException {
        Pom known = poms.get(c.toString());
        if (known != null) return known;
        Pom pom = new Pom();
        Model m = model(c, 0);
        pom.packaging = m.packaging;
        for (Element d : children(child(m.root, "dependencies"), "dependency")) {
            String g = m.interpolate(text(d, "groupId"));
            String a = m.interpolate(text(d, "artifactId"));
            String v = m.interpolate(text(d, "version"));
            String scope = m.interpolate(text(d, "scope"));
            String type = m.interpolate(text(d, "type"));
            if (g == null || a == null) continue;
            String[] managed = m.managed.get(g + ":" + a);
            if (v == null && managed != null) v = managed[0];
            if (scope == null && managed != null) scope = managed[1];
            if (v == null) throw new IOException("no version for its dependency " + g + ":" + a);
            Set<String> exclusions = new LinkedHashSet<>();
            for (Element x : children(child(d, "exclusions"), "exclusion")) {
                exclusions.add(m.interpolate(text(x, "groupId")) + ":" + m.interpolate(text(x, "artifactId")));
            }
            pom.dependencies.add(new Dependency(new Coordinates(g, a, version(v)), scope == null ? "compile" : scope.trim(),
                    "true".equals(m.interpolate(text(d, "optional"))), type == null ? "jar" : type.trim(), exclusions));
        }
        poms.put(c.toString(), pom);
        return pom;
    }

    /** A version as POMs give it: a plain one, or a range such as [1.2,2.0), for which its lowest version. */
    private static String version(String v) {
        v = v.trim();
        if (!v.startsWith("[") && !v.startsWith("(")) return v;
        String inner = v.substring(1, v.length() - 1);
        String low = inner.split(",", -1)[0].trim();
        if (low.isEmpty()) throw new IllegalArgumentException("version range " + v + " has no lowest version");
        return low;
    }

    /** A POM with its parents' properties, group, version and dependency management. */
    private final class Model {
        Element root;
        String packaging = "jar";
        final Map<String, String> properties = new HashMap<>();
        /** group:artifact to {version, scope}. */
        final Map<String, String[]> managed = new HashMap<>();

        String interpolate(String s) {
            if (s == null) return null;
            for (int i = 0; i < 10 && s.contains("${"); i++) {
                Matcher mt = PROPERTY.matcher(s);
                StringBuilder sb = new StringBuilder();
                while (mt.find()) {
                    String value = properties.get(mt.group(1));
                    mt.appendReplacement(sb, Matcher.quoteReplacement(value != null ? value : mt.group()));
                }
                mt.appendTail(sb);
                if (sb.toString().equals(s)) break;
                s = sb.toString();
            }
            return s.trim();
        }
    }

    private Model model(Coordinates c, int depth) throws IOException {
        if (depth > 20) throw new IOException("its POM's parents go round in a circle");
        Path file = download(c, "pom");
        Document doc;
        try (InputStream in = Files.newInputStream(file)) {
            DocumentBuilderFactory f = DocumentBuilderFactory.newInstance();
            f.setNamespaceAware(false);
            f.setExpandEntityReferences(false);
            f.setFeature("http://apache.org/xml/features/disallow-doctype-decl", true);
            doc = f.newDocumentBuilder().parse(in);
        } catch (IOException e) {
            throw e;
        } catch (Exception e) {
            throw new IOException("unreadable POM " + file + ": " + e.getMessage(), e);
        }
        Model m = new Model();
        m.root = doc.getDocumentElement();
        Element parent = child(m.root, "parent");
        String groupId = text(m.root, "groupId"), version = text(m.root, "version");
        if (parent != null) {
            Coordinates pc = new Coordinates(text(parent, "groupId"), text(parent, "artifactId"), text(parent, "version"));
            Model p = model(pc, depth + 1);
            m.properties.putAll(p.properties);
            m.managed.putAll(p.managed);
            m.properties.put("project.parent.version", pc.version());
            m.properties.put("project.parent.groupId", pc.group());
            if (groupId == null) groupId = pc.group();
            if (version == null) version = pc.version();
        }
        if (groupId == null) groupId = c.group();
        if (version == null) version = c.version();
        for (Element p : children(child(m.root, "properties"), null)) m.properties.put(p.getTagName(), p.getTextContent().trim());
        for (String prefix : new String[]{"project.", "pom.", ""}) {
            m.properties.put(prefix + "groupId", groupId);
            m.properties.put(prefix + "version", version);
            m.properties.put(prefix + "artifactId", c.artifact());
        }
        String packaging = text(m.root, "packaging");
        if (packaging != null) m.packaging = m.interpolate(packaging);
        for (Element d : children(child(child(m.root, "dependencyManagement"), "dependencies"), "dependency")) {
            String g = m.interpolate(text(d, "groupId")), a = m.interpolate(text(d, "artifactId"));
            String v = m.interpolate(text(d, "version")), scope = m.interpolate(text(d, "scope"));
            if (g == null || a == null || v == null) continue;
            if ("import".equals(scope)) {
                // A bill of materials: its versions are managed here too.
                try {
                    Model bom = model(new Coordinates(g, a, version(v)), depth + 1);
                    bom.managed.forEach(m.managed::putIfAbsent);
                } catch (IOException e) {
                    // a BOM that can't be read only leaves its versions unmanaged
                }
                continue;
            }
            m.managed.put(g + ":" + a, new String[]{version(v), scope});
        }
        return m;
    }

    private static Element child(Element parent, String tag) {
        if (parent == null) return null;
        for (Node n = parent.getFirstChild(); n != null; n = n.getNextSibling()) {
            if (n instanceof Element e && e.getTagName().equals(tag)) return e;
        }
        return null;
    }

    /** The element children of {@code parent} named {@code tag} (all of them for null). */
    private static List<Element> children(Element parent, String tag) {
        List<Element> out = new ArrayList<>();
        if (parent == null) return out;
        for (Node n = parent.getFirstChild(); n != null; n = n.getNextSibling()) {
            if (n instanceof Element e && (tag == null || e.getTagName().equals(tag))) out.add(e);
        }
        return out;
    }

    private static String text(Element parent, String tag) {
        Element e = child(parent, tag);
        if (e == null) return null;
        String t = e.getTextContent().trim();
        return t.isEmpty() ? null : t;
    }

    // ---- artifacts -------------------------------------------------------------------------------

    /**
     * The jars of a library's classes: its jar, or its AAR's classes.jar and libs/*.jar (extracted
     * next to the AAR, once). A POM-only library (a parent or a BOM) has none.
     */
    private List<Path> jars(Coordinates c, String packaging) throws IOException {
        String ext = switch (packaging.toLowerCase(Locale.ROOT)) {
            case "aar" -> "aar";
            case "pom" -> null;
            default -> "jar";   // jar, bundle (OSGi), and other packagings that publish a jar
        };
        Path file;
        if (ext == null) {
            return List.of();
        }
        try {
            file = download(c, ext);
        } catch (NotFound e) {
            // Some POMs name the wrong packaging (an AAR's POM that says jar, and the other way round).
            String other = ext.equals("aar") ? "jar" : "aar";
            try {
                file = download(c, other);
                ext = other;
            } catch (NotFound e2) {
                throw new IOException("no ." + ext + " or ." + other + " for it in " + String.join(", ", repositories));
            }
        }
        return ext.equals("aar") ? aarJars(file) : List.of(file);
    }

    /** An AAR's classes.jar and libs/*.jar, extracted into a folder beside it. */
    static List<Path> aarJars(Path aar) throws IOException {
        Path dir = aar.resolveSibling(aar.getFileName().toString().replaceFirst("\\.aar$", "") + "-aar");
        Path done = dir.resolve(".extracted");
        List<Path> out = new ArrayList<>();
        if (!Files.isRegularFile(done) || Files.getLastModifiedTime(done).compareTo(Files.getLastModifiedTime(aar)) < 0) {
            Files.createDirectories(dir);
            try (ZipFile zip = new ZipFile(aar.toFile())) {
                for (ZipEntry e : java.util.Collections.list(zip.entries())) {
                    String n = e.getName();
                    boolean wanted = n.equals("classes.jar") || (n.startsWith("libs/") && n.endsWith(".jar") && n.indexOf('/', 5) < 0);
                    if (!wanted || e.isDirectory()) continue;
                    Path target = dir.resolve(n.replace('/', '_'));
                    try (InputStream in = zip.getInputStream(e)) {
                        copyAtomically(in, target);
                    }
                }
            }
            Files.writeString(done, aar.getFileName().toString());
        }
        try (var s = Files.list(dir)) {
            s.filter(p -> p.getFileName().toString().endsWith(".jar")).sorted().forEach(out::add);
        }
        return out;
    }

    private static final class NotFound extends IOException {
        NotFound(String m) {
            super(m);
        }
    }

    /** A file of a library from the cache, or else from the first repository that has it. */
    private Path download(Coordinates c, String ext) throws IOException {
        String rel = c.group().replace('.', '/') + "/" + c.artifact() + "/" + c.version() + "/" + c.artifact() + "-" + c.version() + "." + ext;
        Path cached = cache.resolve(rel);
        if (Files.isRegularFile(cached)) return cached;
        Path missing = cache.resolve(rel + ".missing");
        // A file none of these repositories had is asked for again after a day (it may have been
        // published since), or at once when the project lists a repository that wasn't asked.
        String asked = String.join("\n", repositories);
        if (Files.isRegularFile(missing) && Files.getLastModifiedTime(missing).toMillis() > System.currentTimeMillis() - 86_400_000L
                && List.of(Files.readString(missing).split("\n")).containsAll(repositories)) {
            throw new NotFound("not found in " + String.join(", ", repositories));
        }
        List<String> failures = new ArrayList<>();
        boolean reachedAll = true;
        for (String repo : repositories) {
            URI uri = URI.create(repo).resolve(rel);
            try {
                if ("file".equals(uri.getScheme())) {
                    Path p = Path.of(uri);
                    if (!Files.isRegularFile(p)) continue;
                    try (InputStream in = Files.newInputStream(p)) {
                        copyAtomically(in, cached);
                    }
                    return cached;
                }
                HttpResponse<InputStream> r = client().send(HttpRequest.newBuilder(uri).timeout(Duration.ofSeconds(60))
                        .header("User-Agent", "ftc-sim").GET().build(), HttpResponse.BodyHandlers.ofInputStream());
                try (InputStream in = r.body()) {
                    if (r.statusCode() == 200) {
                        copyAtomically(in, cached);
                        return cached;
                    }
                    if (r.statusCode() != 404 && r.statusCode() != 410) {
                        failures.add(repo + " answered " + r.statusCode());
                        reachedAll = false;
                    }
                }
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                throw new IOException("interrupted while downloading " + uri);
            } catch (IOException | IllegalArgumentException e) {
                failures.add(repo + ": " + (e.getMessage() == null ? e.getClass().getSimpleName() : e.getMessage()));
                reachedAll = false;
            }
        }
        if (reachedAll) {
            Files.createDirectories(missing.getParent());
            Files.writeString(missing, asked);
            throw new NotFound("not found in " + String.join(", ", repositories));
        }
        throw new IOException("could not download " + rel + " (" + String.join("; ", failures) + ")");
    }

    private synchronized HttpClient client() {
        if (http == null) {
            http = HttpClient.newBuilder().followRedirects(HttpClient.Redirect.NORMAL).connectTimeout(Duration.ofSeconds(20)).build();
        }
        return http;
    }

    /** Writes a file whole or not at all, so two simulators filling one cache never see half a jar. */
    private static void copyAtomically(InputStream in, Path target) throws IOException {
        Files.createDirectories(target.getParent());
        Path tmp = Files.createTempFile(target.getParent(), target.getFileName().toString(), ".part");
        try {
            Files.copy(in, tmp, StandardCopyOption.REPLACE_EXISTING);
            try {
                Files.move(tmp, target, StandardCopyOption.ATOMIC_MOVE, StandardCopyOption.REPLACE_EXISTING);
            } catch (java.nio.file.AtomicMoveNotSupportedException e) {
                Files.move(tmp, target, StandardCopyOption.REPLACE_EXISTING);
            }
        } finally {
            Files.deleteIfExists(tmp);
        }
    }

    // ---- versions ---------------------------------------------------------------------------------

    /**
     * Orders versions as Maven and Gradle do, closely enough for libraries' versions: numbers by
     * value (1.10 after 1.9), a release after its pre-releases (1.0 after 1.0-rc1 and 1.0-SNAPSHOT).
     */
    public static int compareVersions(String a, String b) {
        List<Object> x = versionParts(a), y = versionParts(b);
        for (int i = 0; i < Math.max(x.size(), y.size()); i++) {
            Object p = i < x.size() ? x.get(i) : null, q = i < y.size() ? y.get(i) : null;
            int c = compareParts(p, q);
            if (c != 0) return c;
        }
        return 0;
    }

    private static List<Object> versionParts(String v) {
        List<Object> out = new ArrayList<>();
        Matcher m = Pattern.compile("\\d+|[A-Za-z]+").matcher(v.toLowerCase(Locale.ROOT));
        while (m.find()) {
            String t = m.group();
            out.add(Character.isDigit(t.charAt(0)) ? (Object) new java.math.BigInteger(t) : t);
        }
        while (!out.isEmpty() && java.math.BigInteger.ZERO.equals(out.get(out.size() - 1))) out.remove(out.size() - 1);
        return out;
    }

    private static final List<String> QUALIFIERS = List.of("snapshot", "alpha", "a", "beta", "b", "milestone", "m", "rc", "cr", "");

    private static int compareParts(Object p, Object q) {
        if (p == null && q == null) return 0;
        // A missing part is a 0 against a number (1.0 is 1.0.0), and the release against a qualifier.
        if (p == null) return q instanceof String s ? -qualifierRank(s) : java.math.BigInteger.ZERO.compareTo((java.math.BigInteger) q);
        if (q == null) return p instanceof String s ? qualifierRank(s) : ((java.math.BigInteger) p).compareTo(java.math.BigInteger.ZERO);
        if (p instanceof java.math.BigInteger a && q instanceof java.math.BigInteger b) return a.compareTo(b);
        if (p instanceof java.math.BigInteger) return 1;    // 1.1 after 1.rc
        if (q instanceof java.math.BigInteger) return -1;
        String s = (String) p, t = (String) q;
        int rs = QUALIFIERS.indexOf(s), rt = QUALIFIERS.indexOf(t);
        if (rs >= 0 && rt >= 0) return Integer.compare(rs, rt);
        if (rs >= 0) return -1;
        if (rt >= 0) return 1;
        return s.compareTo(t);
    }

    /** -1 for a pre-release qualifier (it comes before the release), +1 for any other (a later variant). */
    private static int qualifierRank(String s) {
        int r = QUALIFIERS.indexOf(s);
        return r >= 0 && r < QUALIFIERS.size() - 1 ? -1 : 1;
    }
}
