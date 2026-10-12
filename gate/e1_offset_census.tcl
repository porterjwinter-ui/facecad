# E1 — OCCT local face-offset robustness census.
#
# For every face of every input shape, attempt a LOCAL face offset
# (BRepOffset_MakeOffset via offsetload/offsetonface/offsetperform) at a
# range of distances, and classify the outcome.
#
# This is the GO/NO-GO gate for the whole project: if OCCT cannot move a
# face and re-heal the solid on real geometry, face push-pull does not
# exist on this kernel.
#
# Usage:  E1_SHAPE=<file> E1_OUT=<csv> DRAWEXE -b -f e1_offset_census.tcl

pload MODELING
pload XSDRAW

set shapefile $env(E1_SHAPE)
set outcsv    $env(E1_OUT)

# ---------------------------------------------------------------- helpers

# Surface class of a face, parsed out of `dump`. A face's own surface is the
# one named by its "- Surface : N" line; the dump also lists neighbouring
# surfaces reached through pcurves, so we must resolve the index rather than
# take the first type we see.
proc surface_type {f} {
    if {[catch {dumpToString $f} d]} {
        if {[catch {set d [dump $f]}]} { return UNKNOWN }
    }
    set idx 1
    foreach line [split $d "\n"] {
        if {[regexp {- Surface : ([0-9]+)} $line -> n]} { set idx $n; break }
    }
    foreach line [split $d "\n"] {
        if {[regexp "^\\s+$idx : (\[A-Za-z\]+)" $line -> t]} { return $t }
    }
    return UNKNOWN
}

proc bbox_diag {s} {
    if {[catch {bounding $s} b]} { return 0 }
    set v [regexp -all -inline {-?[0-9.eE+-]+} $b]
    if {[llength $v] < 6} { return 0 }
    lassign $v x1 y1 z1 x2 y2 z2
    return [expr {sqrt(pow($x2-$x1,2)+pow($y2-$y1,2)+pow($z2-$z1,2))}]
}

# success | invalid | selfintersect | exception
proc try_offset {shape face dist} {
    if {[catch {
        offsetparameter 1e-7 p i
        offsetload $shape 0
        offsetonface $face $dist
        offsetperform __e1res
    } err]} {
        return [list exception [string range $err 0 110]]
    }
    if {![info exists ::__unused] && [catch {whatis __e1res} w]} {
        return [list exception "no-result"]
    }
    if {[catch {checkshape __e1res} chk]} {
        return [list invalid [string range $chk 0 110]]
    }
    if {[string match -nocase "*valid*" $chk] && ![string match -nocase "*not*" $chk]} {
        return [list success ""]
    }
    return [list invalid [string range $chk 0 110]]
}

# ------------------------------------------------------------------ driver

set fh [open $outcsv a]
# shape,face,surftype,dist_mm,dist_rel,outcome,detail
proc emit {fh args} { puts $fh [join $args ","]; flush $fh }

set base [file rootname [file tail $shapefile]]

if {[catch {
    switch -- [string tolower [file extension $shapefile]] {
        .brep   { restore  $shapefile S }
        .step - .stp { stepread $shapefile S *; set S S_1 }
        .iges - .igs { igesbrep $shapefile S * }
        default { restore $shapefile S }
    }
} err]} {
    emit $fh $base "-" "-" "-" "-" "loadfail" "\"[string range $err 0 90]\""
    close $fh
    exit 0
}

set diag [bbox_diag S]
if {$diag <= 0} { set diag 1.0 }

# Faces of the shape.
if {[catch {explode S F} faces]} { set faces {} }
set nfaces [llength $faces]
puts "SHAPE $base faces=$nfaces diag=[format %.3f $diag]"

set DISTS [list 0.1 -0.1 1.0 -1.0 5.0 -5.0]

set fi 0
foreach f $faces {
    incr fi
    set st [surface_type $f]
    foreach d $DISTS {
        # skip offsets that are absurd for the part's scale
        if {abs($d) > 0.5 * $diag} {
            emit $fh $base $f $st $d [format %.4f [expr {$d/$diag}]] skipped-scale ""
            continue
        }
        lassign [try_offset S $f $d] outcome detail
        set detail [string map {, ; \" ' \n " "} $detail]
        emit $fh $base $f $st $d [format %.4f [expr {$d/$diag}]] $outcome "\"$detail\""
    }
}

close $fh
puts "DONE $base"
exit 0
