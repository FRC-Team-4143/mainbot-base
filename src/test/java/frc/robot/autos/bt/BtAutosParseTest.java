package frc.robot.autos.bt;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.marswars.auto.BehaviorTreeAuto;
import com.marswars.bt.core.BehaviorTreeFactory;
import com.marswars.bt.core.PortType;
import com.marswars.bt.core.TreeSpec;
import com.marswars.bt.xml.BtXmlParser;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Every XML auto (deploy/autos/trees/*.xml, plus trees/unlisted/*.xml) must load with the robot's
 * node set and only name trajectories that exist in deploy/choreo.
 */
class BtAutosParseTest {
    private static final Path AUTOS = Path.of("src/main/deploy/autos/trees");
    private static final Path CHOREO = Path.of("src/main/deploy/choreo");
    private static final Path NODE_SPEC = Path.of("src/main/deploy/autos/nodes.xml");

    private static BehaviorTreeFactory factory() {
        BehaviorTreeFactory factory = new BehaviorTreeFactory(() -> 0.0);
        AutoNodes.registerNodes(factory);
        return factory;
    }

    private static List<Path> allAutos() {
        List<Path> files = new ArrayList<>(BehaviorTreeAuto.listAutos(AUTOS));
        if (Files.isDirectory(AUTOS.resolve("unlisted"))) {
            files.addAll(BehaviorTreeAuto.listAutos(AUTOS.resolve("unlisted")));
        }
        return files;
    }

    @Test
    void everyAutoLoads() {
        List<Path> autos = allAutos();
        assertFalse(autos.isEmpty(), "no autos in " + AUTOS);

        List<String> problems = new ArrayList<>();
        for (Path file : autos) {
            try {
                BehaviorTreeFactory factory = factory();
                factory.createTreeFromFile(file);
                TreeSpec spec = BtXmlParser.parse(file);
                for (String name : factory.literalPortValues(spec, PortType.TRAJECTORY)) {
                    if (!Files.exists(CHOREO.resolve(name + ".traj"))) {
                        problems.add(file.getFileName() + ": no deploy/choreo/" + name + ".traj");
                    }
                }
            } catch (RuntimeException e) {
                problems.add(file.getFileName() + ": " + e.getMessage());
            }
        }
        assertTrue(problems.isEmpty(), String.join("\n", problems));
    }

    @Test
    void nodeSpecIsUpToDate() throws Exception {
        String generated = factory().writeTreeNodesModelXml(false);
        if (Boolean.getBoolean("bt.updateNodeSpec")) {
            Files.writeString(NODE_SPEC, generated);
        }
        // Not assertEquals: its message would print the whole file twice
        assertTrue(
                Files.exists(NODE_SPEC) && generated.equals(Files.readString(NODE_SPEC)),
                NODE_SPEC + " is out of date; run ./gradlew test -PupdateNodeSpec");
    }
}
