// Finds 4-byte-aligned float (and 8-byte double) constants equal to the given
// values in initialized read-only memory, and lists the instructions that read
// them, so a threshold such as 1.44 (1.2 m squared) or cos 10 degrees leads to
// the functions that compare against it. Read-only.
// Arguments: <out file> <value> [<value> ...]   (decimal, or 0x........ raw float bits)
//@category ETS2
import ghidra.app.script.GhidraScript;
import ghidra.program.model.address.Address;
import ghidra.program.model.listing.Function;
import ghidra.program.model.listing.Instruction;
import ghidra.program.model.mem.MemoryBlock;
import ghidra.program.model.symbol.Reference;
import java.io.File;
import java.io.FileOutputStream;
import java.io.OutputStreamWriter;
import java.io.PrintWriter;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;

public class FloatRefs extends GhidraScript {
    @Override
    public void run() throws Exception {
        String[] args = getScriptArgs();
        File out = new File(args[0]);
        out.getAbsoluteFile().getParentFile().mkdirs();
        long base = currentProgram.getImageBase().getOffset();
        try (PrintWriter writer = new PrintWriter(new OutputStreamWriter(new FileOutputStream(out), StandardCharsets.UTF_8))) {
            writer.println("value,kind,constant,from,function_entry,function,instruction");
            for (int i = 1; i < args.length; ++i) {
                String arg = args[i];
                float f;
                if (arg.startsWith("0x")) f = Float.intBitsToFloat((int) Long.parseLong(arg.substring(2), 16));
                else f = Float.parseFloat(arg);
                double d = arg.startsWith("0x") ? f : Double.parseDouble(arg);
                int fbits = Float.floatToRawIntBits(f);
                long dbits = Double.doubleToRawLongBits(d);
                int found = 0;
                for (MemoryBlock block : currentProgram.getMemory().getBlocks()) {
                    if (!block.isInitialized() || block.isExecute() || block.isWrite()) continue;
                    long size = block.getSize();
                    byte[] bytes = new byte[(int) Math.min(size, Integer.MAX_VALUE)];
                    block.getBytes(block.getStart(), bytes);
                    ByteBuffer buffer = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN);
                    for (int o = 0; o + 4 <= bytes.length; o += 4) {
                        boolean isFloat = buffer.getInt(o) == fbits;
                        boolean isDouble = (o % 8 == 0) && o + 8 <= bytes.length && buffer.getLong(o) == dbits;
                        if (!isFloat && !isDouble) continue;
                        Address at = block.getStart().add(o);
                        for (Reference reference : getReferencesTo(at)) {
                            Address from = reference.getFromAddress();
                            Instruction instruction = getInstructionAt(from);
                            if (instruction == null) continue;
                            Function function = getFunctionContaining(from);
                            writer.printf("%s,%s,%X,%X,%s,%s,\"%s\"%n", arg, isDouble ? "double" : "float",
                                          at.getOffset() - base, from.getOffset() - base,
                                          function == null ? "" : String.format("%X", function.getEntryPoint().getOffset() - base),
                                          function == null ? "" : function.getName(true), instruction.toString().replace("\"", "'"));
                            ++found;
                        }
                    }
                }
                println(arg + ": " + found + " code references");
            }
        }
    }
}
