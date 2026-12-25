//! The text of a STEP file (ISO 10303-21): `#12 = NAME(1.5, #3, 'text', .T., (1, 2));`. Only the
//! places of the entities are noted at first; each is read when somebody asks for it, because most of a
//! large file is of no interest here.

use std::collections::HashMap;

#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    Number(f64),
    Ref(u32),
    /// Text, or an enumeration such as `.T.` without its points.
    Word(String),
    List(Vec<Value>),
    /// `NAME(...)` inside another entity.
    Typed(Record),
    /// `$` or `*`.
    Nothing,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Record {
    pub name: String,
    pub args: Vec<Value>,
}

/// One entity: a single record, or several that share a number.
#[derive(Clone, Debug)]
pub struct Entity(pub Vec<Record>);

impl Value {
    pub fn number(&self) -> Option<f64> {
        match self {
            Value::Number(v) => Some(*v),
            Value::Typed(r) => r.args.first()?.number(),
            _ => None,
        }
    }

    pub fn id(&self) -> Option<u32> {
        if let Value::Ref(i) = self { Some(*i) } else { None }
    }

    pub fn list(&self) -> &[Value] {
        if let Value::List(l) = self { l } else { &[] }
    }

    /// Everything but a clear "false" counts as true.
    pub fn is_true(&self) -> bool {
        !matches!(self, Value::Word(w) if w == "F")
    }

    pub fn ids(&self) -> Vec<u32> {
        self.list().iter().filter_map(Value::id).collect()
    }

    pub fn numbers(&self) -> Vec<f64> {
        self.list().iter().filter_map(Value::number).collect()
    }
}

impl Record {
    pub fn arg(&self, i: usize) -> &Value {
        self.args.get(i).unwrap_or(&Value::Nothing)
    }
}

impl Entity {
    pub fn part(&self, name: &str) -> Option<&Record> {
        self.0.iter().find(|r| r.name == name)
    }

    /// The name of a simple entity; that of the first part otherwise.
    pub fn name(&self) -> &str {
        self.0.first().map_or("", |r| &r.name)
    }

    pub fn arg(&self, i: usize) -> &Value {
        self.0.first().map_or(&Value::Nothing, |r| r.arg(i))
    }
}

pub struct File<'a> {
    data: &'a [u8],
    places: HashMap<u32, (usize, usize)>,
    kinds: HashMap<&'static str, Vec<u32>>,
}

impl<'a> File<'a> {
    /// `kinds` are the names by which entities will be looked for.
    pub fn new(data: &'a [u8], kinds: &[&'static str]) -> Result<Self, String> {
        let head = &data[..data.len().min(4096)];
        if !head.windows(12).any(|w| w.eq_ignore_ascii_case(b"ISO-10303-21")) {
            return Err("not a STEP file".into());
        }
        let mut file = File { data, places: HashMap::new(), kinds: HashMap::new() };
        let (mut i, mut start) = (0, 0);
        while i < data.len() {
            match data[i] {
                b'\'' => i = skip_text(data, i),
                b'/' if data.get(i + 1) == Some(&b'*') => i = skip_comment(data, i),
                b';' => {
                    file.note(start, i, kinds);
                    i += 1;
                    start = i;
                }
                _ => i += 1,
            }
        }
        if file.places.is_empty() { Err("STEP: no entities".into()) } else { Ok(file) }
    }

    fn note(&mut self, start: usize, end: usize, kinds: &[&'static str]) {
        let mut p = Reader { data: &self.data[..end], at: start };
        p.space();
        let Some(id) = p.reference() else { return };
        p.space();
        if !p.take(b'=') {
            return;
        }
        p.space();
        self.places.insert(id, (p.at, end));
        if p.peek() == Some(b'(') {
            // Several records: every name in them that is asked for.
            let text = &self.data[p.at..end];
            let mut k = 0;
            while k < text.len() {
                match text[k] {
                    b'\'' => k = skip_text(text, k),
                    c if c.is_ascii_uppercase() => {
                        let n = text[k..].iter().take_while(|c| is_name(**c)).count();
                        self.count(&text[k..k + n], id, kinds);
                        k += n;
                    }
                    _ => k += 1,
                }
            }
        } else {
            let n = self.data[p.at..end].iter().take_while(|c| is_name(**c)).count();
            self.count(&self.data[p.at..p.at + n], id, kinds);
        }
    }

    fn count(&mut self, name: &[u8], id: u32, kinds: &[&'static str]) {
        if let Some(k) = kinds.iter().find(|k| k.as_bytes().eq_ignore_ascii_case(name)) {
            self.kinds.entry(k).or_default().push(id);
        }
    }

    pub fn of_kind(&self, name: &str) -> &[u32] {
        self.kinds.get(name).map_or(&[], Vec::as_slice)
    }

    pub fn get(&self, id: u32) -> Option<Entity> {
        let (start, end) = *self.places.get(&id)?;
        let mut p = Reader { data: &self.data[..end], at: start };
        if !p.take(b'(') {
            return Some(Entity(vec![p.record(0)?]));
        }
        let mut all = vec![];
        loop {
            p.space();
            if p.peek()? == b')' {
                return Some(Entity(all));
            }
            all.push(p.record(0)?);
        }
    }

    /// The entity behind a value.
    pub fn at(&self, v: &Value) -> Option<Entity> {
        self.get(v.id()?)
    }
}

fn is_name(c: u8) -> bool {
    c.is_ascii_alphanumeric() || c == b'_' || c == b'!'
}

/// Behind the closing quote; a doubled one belongs to the text.
fn skip_text(d: &[u8], mut i: usize) -> usize {
    i += 1;
    while i < d.len() {
        if d[i] == b'\'' {
            if d.get(i + 1) != Some(&b'\'') {
                return i + 1;
            }
            i += 1;
        }
        i += 1;
    }
    i
}

fn skip_comment(d: &[u8], i: usize) -> usize {
    d[i + 2..].windows(2).position(|w| w == b"*/").map_or(d.len(), |n| i + n + 4)
}

/// Deeper than any real entity.
const DEEPEST: usize = 64;

struct Reader<'a> {
    data: &'a [u8],
    at: usize,
}

impl Reader<'_> {
    fn peek(&self) -> Option<u8> {
        self.data.get(self.at).copied()
    }

    fn take(&mut self, c: u8) -> bool {
        let there = self.peek() == Some(c);
        self.at += there as usize;
        there
    }

    fn space(&mut self) {
        while let Some(c) = self.peek() {
            if c == b'/' && self.data.get(self.at + 1) == Some(&b'*') {
                self.at = skip_comment(self.data, self.at);
            } else if c.is_ascii_whitespace() {
                self.at += 1;
            } else {
                break;
            }
        }
    }

    fn word(&mut self, belongs: impl Fn(u8) -> bool) -> &str {
        let start = self.at;
        while self.peek().is_some_and(&belongs) {
            self.at += 1;
        }
        std::str::from_utf8(&self.data[start..self.at]).unwrap_or_default()
    }

    fn reference(&mut self) -> Option<u32> {
        if !self.take(b'#') {
            return None;
        }
        self.word(|c| c.is_ascii_digit()).parse().ok()
    }

    fn record(&mut self, depth: usize) -> Option<Record> {
        self.space();
        let name = self.word(is_name).to_ascii_uppercase();
        self.space();
        if name.is_empty() || !self.take(b'(') {
            return None;
        }
        Some(Record { name, args: self.list(depth + 1)? })
    }

    /// Behind the opening bracket, to behind the closing one.
    fn list(&mut self, depth: usize) -> Option<Vec<Value>> {
        let mut out = vec![];
        if depth > DEEPEST {
            return None;
        }
        loop {
            self.space();
            match self.peek()? {
                b')' => {
                    self.at += 1;
                    return Some(out);
                }
                b',' => self.at += 1,
                _ => out.push(self.value(depth)?),
            }
        }
    }

    fn value(&mut self, depth: usize) -> Option<Value> {
        Some(match self.peek()? {
            b'#' => Value::Ref(self.reference()?),
            b'$' | b'*' => {
                self.at += 1;
                Value::Nothing
            }
            b'(' => {
                self.at += 1;
                Value::List(self.list(depth + 1)?)
            }
            b'\'' => {
                let end = skip_text(self.data, self.at);
                let text = self.data.get(self.at + 1..end.saturating_sub(1)).unwrap_or_default();
                self.at = end;
                Value::Word(String::from_utf8_lossy(text).into_owned())
            }
            b'"' => {
                self.at += 1;
                let w = self.word(|c| c != b'"').to_string();
                self.at += 1;
                Value::Word(w)
            }
            b'.' if self.data.get(self.at + 1).is_some_and(u8::is_ascii_alphabetic) => {
                self.at += 1;
                let w = self.word(is_name).to_ascii_uppercase();
                self.take(b'.');
                Value::Word(w)
            }
            c if c.is_ascii_alphabetic() => Value::Typed(self.record(depth)?),
            _ => Value::Number(self.word(|c| c.is_ascii_digit() || b"+-.eE".contains(&c)).parse().ok()?),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn entities_of_every_form() {
        let text = b"ISO-10303-21;\nHEADER;FILE_NAME('a;b');ENDSEC;DATA;\n#1=POINT('it''s; fine',(1.,-2.5E-1,3));/* #9=X(); */\n\
            #2 = (A(.T.,$) B(#1,*, PARAMETER_VALUE(0.5)) );#3=BROKEN(1,;ENDSEC;";
        let f = File::new(text, &["POINT", "B"]).unwrap();
        assert_eq!((f.of_kind("POINT"), f.of_kind("B")), (&[1][..], &[2][..]));
        let p = f.get(1).unwrap();
        assert_eq!(p.arg(0), &Value::Word("it''s; fine".into()));
        assert_eq!(p.arg(1).numbers(), [1.0, -0.25, 3.0]);
        let e = f.get(2).unwrap();
        assert!(e.part("A").unwrap().arg(0).is_true());
        assert_eq!(e.part("B").unwrap().arg(2).number(), Some(0.5));
        assert!(f.get(3).is_none() && f.get(9).is_none());
        assert!(File::new(b"solid x", &[]).is_err());
    }
}
