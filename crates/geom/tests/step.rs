//! STEP files: volumes and places against what is known of the shapes.

use glam::{Vec3, vec3};
use k3d_geom::{scene::Shape, step};
use std::f32::consts::PI;

const HEAD: &str = "ISO-10303-21;HEADER;ENDSEC;DATA;
#1=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#2))REPRESENTATION_CONTEXT('',''));
#2=(CONVERSION_BASED_UNIT('DEGREE',#3)NAMED_UNIT(#4)PLANE_ANGLE_UNIT());#3=PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.017453292519943),#5);
#5=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#10=CARTESIAN_POINT('',(0.,0.,0.));#11=DIRECTION('',(0.,0.,1.));#12=DIRECTION('',(1.,0.,0.));#13=AXIS2_PLACEMENT_3D('',#10,#11,#12);
#14=CARTESIAN_POINT('',(0.,0.,2.));#15=AXIS2_PLACEMENT_3D('',#14,#11,#12);
";

/// A cone frustum between z = 0 and 2, radius 2 below and 2 - 2 tan(slope) above, without a seam: solid #50.
fn frustum(slope: f64) -> String {
    let top = 2.0 - 2.0 * slope.to_radians().tan();
    format!(
        "#20=CARTESIAN_POINT('',(2.,0.,0.));#21=VERTEX_POINT('',#20);#22=CARTESIAN_POINT('',({top},0.,2.));#23=VERTEX_POINT('',#22);
#24=CIRCLE('',#13,2.);#25=CIRCLE('',#15,{top});#26=EDGE_CURVE('',#21,#21,#24,.T.);#27=EDGE_CURVE('',#23,#23,#25,.T.);
#30=ORIENTED_EDGE('',*,*,#26,.T.);#31=ORIENTED_EDGE('',*,*,#27,.F.);#32=ORIENTED_EDGE('',*,*,#26,.F.);#33=ORIENTED_EDGE('',*,*,#27,.T.);
#34=EDGE_LOOP('',(#30));#35=EDGE_LOOP('',(#31));#36=EDGE_LOOP('',(#32));#37=EDGE_LOOP('',(#33));
#38=FACE_BOUND('',#34,.T.);#39=FACE_BOUND('',#35,.T.);#40=FACE_OUTER_BOUND('',#36,.T.);#41=FACE_OUTER_BOUND('',#37,.T.);
#42=CONICAL_SURFACE('',#13,2.,-{slope});#43=PLANE('',#13);#44=PLANE('',#15);
#45=ADVANCED_FACE('',(#38,#39),#42,.T.);#46=ADVANCED_FACE('',(#40),#43,.F.);#47=ADVANCED_FACE('',(#41),#44,.T.);
#48=CLOSED_SHELL('',(#45,#46,#47));#50=MANIFOLD_SOLID_BREP('',#48);#51=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#13,#50),#1);
"
    )
}

#[test]
fn a_part_without_a_seam_is_closed_and_has_its_volume() {
    // Angles in degrees, as the file says.
    let (m, count) = step::read((HEAD.to_string() + &frustum(30.0) + "ENDSEC;").as_bytes()).unwrap();
    assert_eq!((count.faces, count.failed), (3, 0));
    let r = 2.0 - 2.0 * 30f32.to_radians().tan();
    let volume = PI * 2.0 / 3.0 * (4.0 + 2.0 * r + r * r);
    assert!((m.volume() / volume - 1.0).abs() < 0.01, "{} instead of {volume}", m.volume());
    assert!(m.open_edge_fraction() < 1e-6);
}

#[test]
fn assemblies_place_turn_and_colour_their_parts() {
    // The same part twice, once at (10, 0, 0) with its axis along x. One relation names the assembly first.
    let assembly = "#60=SHAPE_REPRESENTATION('',(#13,#64,#68),#1);
#61=CARTESIAN_POINT('',(10.,0.,0.));#62=DIRECTION('',(1.,0.,0.));#63=DIRECTION('',(0.,1.,0.));#64=AXIS2_PLACEMENT_3D('',#61,#62,#63);
#67=CARTESIAN_POINT('',(0.,20.,0.));#68=AXIS2_PLACEMENT_3D('',#67,#11,#12);
#70=ITEM_DEFINED_TRANSFORMATION('','',#13,#64);#71=(REPRESENTATION_RELATIONSHIP('','',#51,#60)REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#70)SHAPE_REPRESENTATION_RELATIONSHIP());
#72=ITEM_DEFINED_TRANSFORMATION('','',#68,#13);#73=(REPRESENTATION_RELATIONSHIP('','',#60,#51)REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#72)SHAPE_REPRESENTATION_RELATIONSHIP());
#80=PRODUCT_DEFINITION('part','',#0,#0);#81=PRODUCT_DEFINITION('whole','',#0,#0);
#82=PRODUCT_DEFINITION_SHAPE('','',#80);#83=SHAPE_DEFINITION_REPRESENTATION(#82,#51);#84=PRODUCT_DEFINITION_SHAPE('','',#81);#85=SHAPE_DEFINITION_REPRESENTATION(#84,#60);
#86=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','','',#81,#80,$);#87=PRODUCT_DEFINITION_SHAPE('','',#86);
#88=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#71,#87);#89=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#73,#87);
#90=COLOUR_RGB('',1.,0.5,0.);#91=FILL_AREA_STYLE_COLOUR('',#90);#92=FILL_AREA_STYLE('',(#91));#93=SURFACE_STYLE_FILL_AREA(#92);
#94=SURFACE_SIDE_STYLE('',(#93));#95=SURFACE_STYLE_USAGE(.BOTH.,#94);#96=PRESENTATION_STYLE_ASSIGNMENT((#95));#97=STYLED_ITEM('',(#96),#50);
#98=SHAPE_REPRESENTATION('its volume',(#50),#1);
ENDSEC;";
    let one = step::read((HEAD.to_string() + &frustum(10.0) + "ENDSEC;").as_bytes()).unwrap().0;
    let (m, _) = step::read((HEAD.to_string() + &frustum(10.0) + assembly).as_bytes()).unwrap();
    assert_eq!(m.tri.len(), 2 * one.tri.len());
    assert!((m.volume() / one.volume() - 2.0).abs() < 1e-3);
    let (lo, hi) = m.bounds();
    let round = 0.02;
    assert!(lo.abs_diff_eq(vec3(-2.0, -2.0, -2.0), round) && hi.abs_diff_eq(vec3(12.0, 22.0, 2.0), round), "{lo} {hi}");
    assert_eq!(m.materials.iter().map(|m| m.color).collect::<Vec<_>>(), [[1.0, 0.5, 0.0]]);
}

/// FTC-11 of the NIST models (<https://www.nist.gov/ctl/smart-connected-systems-division/smart-connected-manufacturing-systems-group/mbe-pmi-0>): a
/// ring with tori.
#[test]
fn a_file_from_a_cad_program() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/nist_ftc_11.stp");
    let (m, count) = step::read(&std::fs::read(&path).unwrap()).unwrap();
    assert_eq!((count.faces, count.failed), (6, 0));
    let (lo, hi) = m.bounds();
    assert!((hi - lo).abs_diff_eq(vec3(63.0, 63.0, 3.0), 0.05), "{}", hi - lo);
    // The AP242 file of the same part gives 5122, read face by face in another order.
    assert!((m.volume() / 5124.0 - 1.0).abs() < 0.005, "{}", m.volume());
    let shape = Shape::import_model(&path).unwrap();
    assert!(matches!(shape, Shape::Model { shell: false, up_z: true, .. }));
}

#[test]
fn what_is_no_solid_says_so() {
    let e = |t: &str| step::load(t.as_bytes()).unwrap_err();
    assert_eq!(e("solid x"), "not a STEP file");
    assert_eq!(e(&(HEAD.to_string() + "ENDSEC;")), "STEP: no solids");
    // Cut off anywhere, or with a number changed, it must not panic.
    let whole = HEAD.to_string() + &frustum(10.0) + "ENDSEC;";
    for n in (0..whole.len()).step_by(37) {
        let _ = step::read(&whole.as_bytes()[..n]);
        let mut other = whole.clone().into_bytes();
        other[n] = b'9';
        let _ = step::read(&other).map(|(m, _)| assert!(m.pos.iter().all(|p: &Vec3| p.is_finite())));
    }
}
