// Lists every reference to each given image RVA with the referencing
// instruction, and follows references that come from data (a pointer table,
// a cvar or unit descriptor) one more level, so a string reached only through
// a table still leads to code. Read-only: it changes nothing in the program.
// Arguments: <out file> <rva> [<rva> ...]
//@category ETS2
import ghidra.app.script.GhidraScript;
import ghidra.program.model.address.Address;
import ghidra.program.model.listing.Data;
import ghidra.program.model.listing.Function;
import ghidra.program.model.listing.Instruction;
import ghidra.program.model.symbol.Reference;
import java.io.File;
import java.io.FileOutputStream;
import java.io.OutputStreamWriter;
import java.io.PrintWriter;
import java.nio.charset.StandardCharsets;

public class ReferenceTree extends GhidraScript {
    long base;
    PrintWriter writer;

    @Override
    public void run() throws Exception {
        String[] args = getScriptArgs();
        File out = new File(args[0]);
        out.getAbsoluteFile().getParentFile().mkdirs();
        base = currentProgram.getImageBase().getOffset();
        try (PrintWriter w = new PrintWriter(new OutputStreamWriter(new FileOutputStream(out), StandardCharsets.UTF_8))) {
            writer = w;
            writer.println("level,target,from,type,function_entry,function,instruction");
            for (int i = 1; i < args.length; ++i) {
                long rva = Long.parseUnsignedLong(args[i].replaceFirst("^(0x|0X)", ""), 16);
                int count = list(0, toAddr(base + rva));
                println(String.format("0x%X: %d references", rva, count));
            }
        }
    }

    int list(int level, Address target) {
        int count = 0;
        for (Reference reference : getReferencesTo(target)) {
            Address from = reference.getFromAddress();
            Function function = getFunctionContaining(from);
            Instruction instruction = getInstructionAt(from);
            writer.printf("%d,%X,%X,%s,%s,%s,\"%s\"%n", level, target.getOffset() - base, from.getOffset() - base,
                          reference.getReferenceType(),
                          function == null ? "" : String.format("%X", function.getEntryPoint().getOffset() - base),
                          function == null ? "" : function.getName(true),
                          instruction == null ? "" : instruction.toString().replace("\"", "'"));
            ++count;
            if (level == 0 && instruction == null && function == null) {
                // A pointer in data: list who reads that slot, and the start of the
                // structure it sits in when the slot is inside a defined datum.
                count += list(1, from);
                Data data = getDataContaining(from);
                if (data != null && !data.getMinAddress().equals(from)) count += list(1, data.getMinAddress());
            }
        }
        return count;
    }
}
