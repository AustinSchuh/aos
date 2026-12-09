//! Tests schemas that are source files or generated, and in this module or
//! another one, including each other.

use external_generated_rust_fbs::aos::testing::boundary::ExternalGeneratedT;
use external_source_rust_fbs::aos::testing::boundary::ExternalSourceT;
use flatbuffers::FlatBufferBuilder;
use local_generated_rust_fbs::aos::testing::boundary::LocalGeneratedT;
use local_source_rust_fbs::aos::testing::boundary::LocalSourceT;

/// Tests that `$includer`, a table in `$crate_name`, uses the types from the
/// crates of the schemas that it includes.
macro_rules! test_includer {
    ($test:ident, $crate_name:ident, $includer:ident, $read:ident) => {
        #[test]
        fn $test() {
            use $crate_name::aos::testing::boundary::{$includer, $read};

            let mut local_source = LocalSourceT::default();
            local_source.value = 1;
            let mut local_generated = LocalGeneratedT::default();
            local_generated.value = 2;
            let mut external_source = ExternalSourceT::default();
            external_source.value = 3;
            let mut external_generated = ExternalGeneratedT::default();
            external_generated.value = 4;

            let mut includer = $includer::default();
            includer.local_source = Some(Box::new(local_source));
            includer.local_generated = Some(Box::new(local_generated));
            includer.external_source = Some(Box::new(external_source));
            includer.external_generated = Some(Box::new(external_generated));

            let mut fbb = FlatBufferBuilder::new();
            let offset = includer.pack(&mut fbb);
            fbb.finish(offset, None);
            let read = $read(fbb.finished_data()).unwrap();
            assert_eq!(read.local_source().unwrap().value(), 1);
            assert_eq!(read.local_generated().unwrap().value(), 2);
            assert_eq!(read.external_source().unwrap().value(), 3);
            assert_eq!(read.external_generated().unwrap().value(), 4);
        }
    };
}

test_includer!(
    local_source,
    local_source_includer_rust_fbs,
    LocalSourceIncluderT,
    root_as_local_source_includer
);
test_includer!(
    local_generated,
    local_generated_includer_rust_fbs,
    LocalGeneratedIncluderT,
    root_as_local_generated_includer
);
test_includer!(
    external_source,
    external_source_includer_rust_fbs,
    ExternalSourceIncluderT,
    root_as_external_source_includer
);
test_includer!(
    external_generated,
    external_generated_includer_rust_fbs,
    ExternalGeneratedIncluderT,
    root_as_external_generated_includer
);
