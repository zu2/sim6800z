# Read the phase cases of each instruction in the marked section.
function fail(message) {
    print FILENAME ":" FNR ": " message > "/dev/stderr"
    failed = 1
    exit 1
}

function finish() {
    if (name == "")
        return
    if (!count)
        fail("no phase cases in " name)
    print "0 };"
    name = ""
}

/^[[:space:]]*BEGIN_INSTRUCTIONS[[:space:]]*$/ {
    if (started)
        fail("duplicate BEGIN_INSTRUCTIONS")
    started = inside = 1
    next
}

/^[[:space:]]*END_INSTRUCTIONS[[:space:]]*$/ {
    if (!inside || !functions)
        fail("unexpected END_INSTRUCTIONS")
    finish()
    inside = 0
    next
}

!inside { next }

/^[[:space:]]*static[[:space:]]+void[[:space:]]+[a-zA-Z_][a-zA-Z_0-9]*[[:space:]]*\(/ {
    finish()
    name = $0
    sub(/^[[:space:]]*static[[:space:]]+void[[:space:]]+/, "", name)
    sub(/[[:space:]]*\(.*/, "", name)
    printf "static const uint8_t %s_timing[] = { ", name
    count = 0
    functions++
    next
}

/^[[:space:]]*case([[:space:]]|[^[:alnum:]_]|$)/ {
    phase = $0
    sub(/^[[:space:]]*case[[:space:]]+/, "", phase)
    if (!name || phase !~ /^(PHI1_AT|PHI2_END_AT)[[:space:]]*\([[:space:]]*[0-9]+[[:space:]]*\)[[:space:]]*:[[:space:]]*\{?[[:space:]]*$/)
        fail("unexpected case in " name)
    sub(/:.*/, "", phase)
    gsub(/[[:space:]]/, "", phase)
    printf "%s, ", phase
    count++
}

END {
    if (!failed && (!started || inside))
        fail("missing instruction marker")
}
