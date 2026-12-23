//! People's comments on a log, for `/logs`: threads, as in a shared document; and its tags.
//!
//! The robot and any number of laptops each have a copy, and change it whether or not they can
//! reach each other.  So each comment has an ID and a version, one more each time it's changed,
//! and merging two copies keeps the latest version of each.  Merging in any order, any number of
//! times, ends the same.  That's why a deleted comment is kept, without its text: otherwise
//! another copy would bring it back.
//!
//! Each comment has
//!
//! * `id`, and `parent`: the comment it replies to, or null for one that starts a thread
//! * `version`: from 1
//! * `author`: whatever name they gave; nobody's is checked
//! * `text`
//! * `created_ms`: when, since 1970
//! * `at_ms`: the moment in the log it's about, as the log has them, or null for all of it
//! * `edited`, `resolved`, `deleted`
//! * `tag`: whether it's a tag, whose `text` is its name.  Its `id` comes from its name, so the
//!   same tag added to two copies is one.  It needs no `author`.
//!
//! Times are whole numbers, which are the same in every copy however often they're read and
//! written.

use std::collections::BTreeMap;

use serde_json::{json, Value};

/// The most characters in a comment, and in a name.
const MAX_TEXT: usize = 2000;
const MAX_AUTHOR: usize = 60;
const MAX_TAG: usize = 30;
/// The most comments on a log, deleted ones included.
const MAX_COMMENTS: usize = 500;

fn is_id(id: &str) -> bool {
    (1..=64).contains(&id.len()) && id.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'-')
}

/// `comment` with only what a comment has, or why it can't be kept.
fn tidy(comment: &Value) -> Result<Value, String> {
    let id = comment["id"]
        .as_str()
        .filter(|id| is_id(id))
        .ok_or("A comment has no ID")?;
    let parent = match &comment["parent"] {
        Value::Null => None,
        parent => Some(
            parent
                .as_str()
                .filter(|parent| is_id(parent))
                .ok_or("A reply isn't to a comment")?,
        ),
    };
    let version = comment["version"]
        .as_u64()
        .filter(|version| (1..=1 << 40).contains(version))
        .ok_or("A comment has no version")?;
    let created = comment["created_ms"]
        .as_i64()
        .ok_or("A comment doesn't say when it was made")?;
    let at = match &comment["at_ms"] {
        Value::Null => None,
        at => Some(
            at.as_i64()
                .ok_or("A comment's moment isn't a whole number")?,
        ),
    };
    let flag = |name: &str| comment[name].as_bool().unwrap_or(false);
    let (deleted, tag) = (flag("deleted"), flag("tag"));
    let author = comment["author"].as_str().unwrap_or_default();
    let author = author.split_whitespace().collect::<Vec<_>>().join(" ");
    if author.is_empty() && !tag {
        return Err("Say who you are".to_string());
    }
    if author.chars().count() > MAX_AUTHOR {
        return Err(format!("That name is longer than {MAX_AUTHOR} characters"));
    }
    let text = match comment["text"].as_str() {
        Some(text) if !deleted => text.trim(),
        _ => "",
    };
    if text.is_empty() && !deleted {
        return Err("The comment is empty".to_string());
    }
    if tag && (text.chars().count() > MAX_TAG || text.contains(char::is_control)) {
        return Err(format!("A tag is one line of up to {MAX_TAG} characters"));
    }
    if text.chars().count() > MAX_TEXT {
        return Err(format!("The comment is longer than {MAX_TEXT} characters"));
    }
    Ok(json!({
        "id": id,
        "parent": parent,
        "version": version,
        "author": author,
        "text": text,
        "created_ms": created,
        "at_ms": at,
        "edited": flag("edited"),
        "resolved": flag("resolved"),
        "deleted": deleted,
        "tag": tag,
    }))
}

/// `ours` with `theirs` merged in, oldest first, or why it can't be.
pub fn merge(ours: &Value, theirs: &Value) -> Result<Value, String> {
    let mut merged: BTreeMap<String, Value> = BTreeMap::new();
    let theirs = theirs.as_array().ok_or("The comments aren't a list")?;
    for comment in ours.as_array().into_iter().flatten().chain(theirs) {
        let comment = tidy(comment)?;
        let id = comment["id"].as_str().unwrap_or_default().to_string();
        // Two people can change the same version: every copy has to pick the same one.
        let rank = |comment: &Value| (comment["version"].as_u64(), comment.to_string());
        match merged.get(&id) {
            Some(have) if rank(have) >= rank(&comment) => {}
            _ => {
                merged.insert(id, comment);
            }
        }
    }
    if merged.len() > MAX_COMMENTS {
        return Err(format!("There are more than {MAX_COMMENTS} comments"));
    }
    let mut merged: Vec<Value> = merged.into_values().collect();
    // Those made at once stay in the order of their IDs.
    merged.sort_by_key(|comment| comment["created_ms"].as_i64());
    Ok(Value::from(merged))
}

/// Those of `ours` that aren't in `theirs` as they are here.
pub fn news(ours: &Value, theirs: &Value) -> Vec<Value> {
    let theirs = theirs.as_array().map(Vec::as_slice).unwrap_or_default();
    ours.as_array()
        .into_iter()
        .flatten()
        .filter(|comment| !theirs.contains(comment))
        .cloned()
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn comment(id: &str, version: u64, text: &str) -> Value {
        tidy(
            &json!({"id": id, "version": version, "author": "Sam", "text": text, "created_ms": 15}),
        )
        .unwrap()
    }

    #[test]
    fn merges_the_same_in_any_order() {
        let first = json!([comment("a", 1, "Jammed"), comment("b", 2, "Again")]);
        let second = json!([comment("a", 2, "Jammed twice"), comment("c", 1, "Fixed")]);
        let both = merge(&first, &second).unwrap();
        assert_eq!(both, merge(&second, &first).unwrap());
        assert_eq!(both, merge(&both, &first).unwrap());
        assert_eq!(both.as_array().unwrap().len(), 3);
        assert_eq!(both[0]["text"], "Jammed twice");
        assert_eq!(news(&both, &first).len(), 2);
        assert!(news(&both, &both).is_empty());

        // Two changes to the same version.
        let (one, other) = (json!([comment("a", 3, "x")]), json!([comment("a", 3, "y")]));
        assert_eq!(merge(&one, &other).unwrap(), merge(&other, &one).unwrap());
    }

    #[test]
    fn deleted_stays_deleted() {
        let made = json!([comment("a", 1, "Oops")]);
        let mut deleted = made[0].clone();
        deleted["version"] = json!(2);
        deleted["deleted"] = json!(true);
        let merged = merge(&made, &json!([deleted])).unwrap();
        assert_eq!(merged[0]["text"], "");
        assert_eq!(merge(&merged, &made).unwrap(), merged);
    }

    #[test]
    fn tags_need_no_name() {
        let tag = |text: &str| json!([{"id": "tag-1", "version": 1, "text": text, "created_ms": 1, "tag": true}]);
        let merged = merge(&json!([]), &tag("driver error")).unwrap();
        assert_eq!(merged[0]["tag"], true);
        assert!(merge(&json!([]), &tag(&"x".repeat(MAX_TAG + 1))).is_err());
        assert!(merge(&json!([]), &tag("two\nlines")).is_err());
    }

    #[test]
    fn refuses_what_isnt_a_comment() {
        let good = comment("a", 1, "Fine");
        for (field, value) in [
            ("id", json!("../a")),
            ("id", json!("")),
            ("parent", json!(3)),
            ("version", json!(0)),
            ("author", json!("  ")),
            ("author", json!("x".repeat(MAX_AUTHOR + 1))),
            ("text", json!(" ")),
            ("text", json!("x".repeat(MAX_TEXT + 1))),
            ("created_ms", Value::Null),
            ("at_ms", json!(1.5)),
        ] {
            let mut bad = good.clone();
            bad[field] = value;
            assert!(merge(&json!([]), &json!([bad])).is_err(), "{field}");
        }
        assert!(merge(&json!([]), &json!({})).is_err());
        let many: Vec<Value> = (0..=MAX_COMMENTS)
            .map(|i| comment(&i.to_string(), 1, "x"))
            .collect();
        assert!(merge(&json!([]), &Value::from(many)).is_err());
    }
}
