//! Tests that flatbuffer_rust_library's crates have the types from their schemas
//! and from everything that those include.

use flatbuffers::FlatBufferBuilder;

/// The included types should be in their own namespace's module.
#[test]
fn included_schema() {
    use shape_rust_fbs::aos::testing::{
        geometry::{Point, Unit},
        root_as_shape, Shape, ShapeArgs,
    };

    let mut fbb = FlatBufferBuilder::new();
    let name = fbb.create_string("line");
    let corners = fbb.create_vector(&[Point::new(1.0, 2.0), Point::new(3.0, 4.0)]);
    let shape = Shape::create(
        &mut fbb,
        &ShapeArgs {
            name: Some(name),
            unit: Unit::INCHES,
            corners: Some(corners),
        },
    );
    fbb.finish(shape, None);

    let shape = root_as_shape(fbb.finished_data()).unwrap();
    assert_eq!(shape.name(), Some("line"));
    assert_eq!(shape.unit(), Unit::INCHES);
    let corners = shape.corners().unwrap();
    assert_eq!(corners.len(), 2);
    assert_eq!(corners.get(1).y(), 4.0);
}

/// drawing.fbs is generated, and only includes point.fbs through shape.fbs.
/// This also uses the object API, which has a struct for each table.
#[test]
fn include_of_an_include() {
    use drawing_rust_fbs::aos::testing::{
        art::{root_as_drawing, DrawingT},
        geometry::{PointT, Unit},
        ShapeT,
    };

    let mut shape = ShapeT::default();
    shape.name = Some("dot".to_string());
    shape.unit = Unit::INCHES;
    shape.corners = Some(vec![PointT { x: 5.0, y: 6.0 }]);
    let mut drawing = DrawingT::default();
    drawing.shapes = Some(vec![shape]);

    let mut fbb = FlatBufferBuilder::new();
    let offset = drawing.pack(&mut fbb);
    fbb.finish(offset, None);

    let read = root_as_drawing(fbb.finished_data()).unwrap();
    assert_eq!(read.shapes().unwrap().get(0).name(), Some("dot"));
    assert_eq!(read.unpack(), drawing);
}

/// shape.fbs and label.fbs are in different packages, and both include
/// point.fbs.  They should use the same Point.
#[test]
fn packages_share_types() {
    use label_rust_fbs::aos::testing::{ArrowT, LabelT};
    use point_rust_fbs::aos::testing::geometry::PointT;
    use shape_rust_fbs::aos::testing::ShapeT;

    let point = PointT { x: 1.0, y: 2.0 };
    let mut shape = ShapeT::default();
    shape.corners = Some(vec![point.clone()]);
    let mut label = LabelT::default();
    label.position = Some(point);
    // Pass it from one crate's types to another's.
    let mut arrow = ArrowT::default();
    arrow.tip = Some(shape.corners.unwrap()[0].clone());
    assert_eq!(arrow.tip, label.position);
}

#[test]
fn schema_from_another_module() {
    use flatbuffers_reflection::reflection::SchemaT;
    use include_reflection_rust_fbs::aos::testing::{root_as_use_schema, UseSchemaT};

    let mut schema = SchemaT::default();
    schema.file_ident = Some("TEST".to_string());
    let mut use_schema = UseSchemaT::default();
    use_schema.schema = Some(Box::new(schema));

    let mut fbb = FlatBufferBuilder::new();
    let offset = use_schema.pack(&mut fbb);
    fbb.finish(offset, None);

    let read = root_as_use_schema(fbb.finished_data()).unwrap();
    assert_eq!(read.schema().unwrap().file_ident(), Some("TEST"));
}
