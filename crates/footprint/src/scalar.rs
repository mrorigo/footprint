//! Exact rational scalars, ticks, times, and closed finite time windows.
//!
//! Every normative numeric value is a canonical rational `numerator /
//! denominator` with a strictly positive denominator, reduced by `gcd`, and
//! zero represented as `0/1`. All arithmetic and comparisons are exact; no
//! floating-point conversion is used for any predicate.
//!
//! Bit lengths are measured as `BigInt::bits()` (bits of the magnitude; zero
//! has zero bits). Every produced canonical scalar is checked against
//! [`NumericLimits::canonical_bits`], and raw intermediates are bounded by
//! conservative preflight bounds against [`NumericLimits::scratch_bits`] before
//! any big-integer operation is delegated. A limit breach is a resource
//! bound or a resource-bound overflow, never a rounding rule: it returns
//! [`ScalarError::NumericLimit`] and cannot justify a proof.

use crate::diagnostics::{BudgetCounter, ModelError, ScalarError, WorkBudget};
use alloc::format;
use alloc::string::String;
use core::cmp::Ordering;
use core::fmt;
use num_bigint::BigInt;
use num_integer::Integer;
use num_rational::BigRational;
use num_traits::{One, Signed, ToPrimitive, Zero};

/// Bit-size and absolute-time limits for one scene or query.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub struct NumericLimits {
    /// Maximum numerator magnitude and denominator bits for validated external inputs.
    pub input_bits: u64,
    /// Maximum numerator magnitude and denominator bits for any produced canonical scalar.
    pub canonical_bits: u64,
    /// Maximum bits of any raw temporary allocated during an exact operation.
    pub scratch_bits: u64,
    /// Inclusive upper bound on explicit finite absolute timestamps.
    pub max_absolute_tick: u64,
}

impl Default for NumericLimits {
    fn default() -> Self {
        Self {
            input_bits: 64,
            canonical_bits: 512,
            scratch_bits: 1024,
            max_absolute_tick: u64::MAX,
        }
    }
}

impl NumericLimits {
    pub fn new(
        input_bits: u64,
        canonical_bits: u64,
        scratch_bits: u64,
    ) -> Result<Self, ModelError> {
        if input_bits == 0
            || canonical_bits == 0
            || scratch_bits == 0
            || input_bits > canonical_bits
            || canonical_bits > scratch_bits
        {
            return Err(ModelError::InputLimit);
        }
        Ok(Self {
            input_bits,
            canonical_bits,
            scratch_bits,
            max_absolute_tick: u64::MAX,
        })
    }

    #[must_use]
    pub fn with_max_absolute_tick(mut self, max_absolute_tick: u64) -> Self {
        self.max_absolute_tick = max_absolute_tick;
        self
    }
}

/// Canonical exact rational number.
///
/// `PartialEq`/`Eq`/`Hash` are structural equality of the canonical form and
/// require no arithmetic. Exact ordering is available only through
/// [`Rational::cmp_checked`], because the `Ord` trait cannot enforce bit or
/// budget limits on cross-multiplication.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct Rational(BigRational);

impl fmt::Display for Rational {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}/{}", self.0.numer(), self.0.denom())
    }
}

impl Rational {
    /// The canonical rational zero (`0/1`), constructed without budget charge.
    pub fn zero() -> Self {
        Self(BigRational::from_integer(BigInt::zero()))
    }

    /// The canonical rational one (`1/1`), constructed without budget charge.
    pub fn one() -> Self {
        Self(BigRational::from_integer(BigInt::one()))
    }

    pub fn is_zero(&self) -> bool {
        self.0.is_zero()
    }

    pub fn is_negative(&self) -> bool {
        self.0.numer().is_negative()
    }

    pub fn numer(&self) -> &BigInt {
        self.0.numer()
    }

    pub fn denom(&self) -> &BigInt {
        self.0.denom()
    }

    pub fn to_canonical_string(&self) -> String {
        format!("{self}")
    }

    /// Construct a canonical rational from raw integers, enforcing input bit
    /// limits before normalization and canonical bit limits afterwards.
    pub fn new(
        numer: BigInt,
        denom: BigInt,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        budget.charge(BudgetCounter::ScalarOps)?;
        budget.charge(BudgetCounter::ScalarNormalizations)?;
        if denom.is_zero() {
            return Err(ScalarError::InvalidRational);
        }
        if bits(&numer) > limits.input_bits || bits(&denom) > limits.input_bits {
            return Err(ScalarError::NumericLimit);
        }
        // gcd(numer, denom) is bounded by min(bits(numer), bits(denom)) <= input_bits.
        let value = BigRational::new(numer, denom);
        Self::from_canonical(value, limits)
    }

    pub fn from_i64(
        value: i64,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        Self::new(BigInt::from(value), BigInt::one(), limits, budget)
    }

    pub fn from_u64(
        value: u64,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        Self::new(BigInt::from(value), BigInt::one(), limits, budget)
    }

    /// Return the exact floor as `u64` when representable.
    pub fn floor_to_u64_checked(
        &self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Option<u64>, ScalarError> {
        budget.charge(BudgetCounter::ScalarOps)?;
        if self.is_negative()
            || self.0.numer().bits() > limits.scratch_bits
            || self.0.denom().bits() > limits.scratch_bits
        {
            return Err(ScalarError::NumericLimit);
        }
        Ok((self.0.numer() / self.0.denom()).to_u64())
    }

    /// Parse a canonical `"numerator/denominator"` string.
    ///
    /// The string form must be fully reduced, have a strictly positive
    /// denominator, disallow leading zeros, and represent zero as `"0/1"`.
    pub fn parse_canonical(
        text: &str,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        let (numer_text, denom_text) = text.split_once('/').ok_or(ScalarError::InvalidRational)?;
        if denom_text.contains('/') {
            return Err(ScalarError::InvalidRational);
        }
        if !is_canonical_integer_token(numer_text, true) {
            return Err(ScalarError::InvalidRational);
        }
        if !is_canonical_integer_token(denom_text, false) {
            return Err(ScalarError::InvalidRational);
        }
        if numer_text == "0" && denom_text != "1" {
            return Err(ScalarError::InvalidRational);
        }
        let numer = parse_bigint(numer_text)?;
        let denom = parse_bigint(denom_text)?;
        if numer.gcd(&denom) != BigInt::one() {
            return Err(ScalarError::InvalidRational);
        }
        Self::new(numer, denom, limits, budget)
    }

    fn from_canonical(value: BigRational, limits: &NumericLimits) -> Result<Self, ScalarError> {
        if bits(value.numer()) > limits.canonical_bits
            || bits(value.denom()) > limits.canonical_bits
        {
            return Err(ScalarError::NumericLimit);
        }
        debug_assert!(value.denom().is_positive());
        Ok(Self(value))
    }

    /// Exact addition with preflight scratch-bit bounds.
    pub fn add(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        budget.charge(BudgetCounter::ScalarOps)?;
        budget.charge(BudgetCounter::ScalarNormalizations)?;
        let (na, da) = self.bits();
        let (nb, db) = rhs.bits();
        // num-rational uses lcm(da, db) <= da*db, so raw numerators are
        // bounded by na+db and nb+da (plus one bit for addition).
        preflight_sum(na, db, 1, limits.scratch_bits)?;
        preflight_sum(nb, da, 1, limits.scratch_bits)?;
        preflight_sum(da, db, 0, limits.scratch_bits)?;
        Self::from_canonical(&self.0 + &rhs.0, limits)
    }

    /// Exact subtraction with preflight scratch-bit bounds.
    pub fn sub(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        budget.charge(BudgetCounter::ScalarOps)?;
        budget.charge(BudgetCounter::ScalarNormalizations)?;
        let (na, da) = self.bits();
        let (nb, db) = rhs.bits();
        preflight_sum(na, db, 1, limits.scratch_bits)?;
        preflight_sum(nb, da, 1, limits.scratch_bits)?;
        preflight_sum(da, db, 0, limits.scratch_bits)?;
        Self::from_canonical(&self.0 - &rhs.0, limits)
    }

    /// Exact multiplication with preflight scratch-bit bounds.
    pub fn mul(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        budget.charge(BudgetCounter::ScalarOps)?;
        budget.charge(BudgetCounter::ScalarNormalizations)?;
        let (na, da) = self.bits();
        let (nb, db) = rhs.bits();
        preflight_sum(na, nb, 0, limits.scratch_bits)?;
        preflight_sum(da, db, 0, limits.scratch_bits)?;
        Self::from_canonical(&self.0 * &rhs.0, limits)
    }

    /// Exact division; division by zero is [`ScalarError::InvalidRational`].
    pub fn div(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        budget.charge(BudgetCounter::ScalarOps)?;
        budget.charge(BudgetCounter::ScalarNormalizations)?;
        if rhs.is_zero() {
            return Err(ScalarError::InvalidRational);
        }
        let (na, da) = self.bits();
        let (nb, db) = rhs.bits();
        preflight_sum(na, db, 0, limits.scratch_bits)?;
        preflight_sum(da, nb, 0, limits.scratch_bits)?;
        Self::from_canonical(&self.0 / &rhs.0, limits)
    }

    /// Exact sign negation; canonical bit lengths are unchanged.
    pub fn neg(
        &self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        budget.charge(BudgetCounter::ScalarOps)?;
        Self::from_canonical(-&self.0, limits)
    }

    /// Exact signed comparison via bounded cross-multiplication.
    pub fn cmp_checked(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Ordering, ScalarError> {
        budget.charge(BudgetCounter::ScalarComparisons)?;
        let (na, da) = self.bits();
        let (nb, db) = rhs.bits();
        preflight_sum(na, db, 0, limits.scratch_bits)?;
        preflight_sum(nb, da, 0, limits.scratch_bits)?;
        let lhs = self.0.numer() * rhs.0.denom();
        let rhs_cross = rhs.0.numer() * self.0.denom();
        Ok(lhs.cmp(&rhs_cross))
    }

    pub fn min_checked<'a>(
        &'a self,
        rhs: &'a Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<&'a Self, ScalarError> {
        if self.cmp_checked(rhs, limits, budget)? == Ordering::Greater {
            Ok(rhs)
        } else {
            Ok(self)
        }
    }

    pub fn max_checked<'a>(
        &'a self,
        rhs: &'a Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<&'a Self, ScalarError> {
        if self.cmp_checked(rhs, limits, budget)? == Ordering::Less {
            Ok(rhs)
        } else {
            Ok(self)
        }
    }

    /// Exact conversion of a finite binary float, if a caller needs a convenience
    /// input. NaN and infinities are rejected; no decimal rounding is performed.
    #[cfg(feature = "std")]
    pub fn from_f64_exact(
        value: f64,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        budget.charge(BudgetCounter::ScalarOps)?;
        budget.charge(BudgetCounter::ScalarNormalizations)?;
        if !value.is_finite() {
            return Err(ScalarError::InvalidRational);
        }
        let numer = BigInt::from(value.to_bits() & ((1u64 << 52) - 1));
        let exp = ((value.to_bits() >> 52) & 0x7ff) as i32;
        let mut n = if exp == 0 {
            numer
        } else {
            numer + (BigInt::one() << 52)
        };
        let shift = exp - 1023 - 52;
        if value.is_sign_negative() {
            n = -n;
        }
        let mut d = BigInt::one();
        if shift < 0 {
            let bits =
                usize::try_from(shift.unsigned_abs()).map_err(|_| ScalarError::NumericLimit)?;
            d <<= bits;
        } else {
            let bits = usize::try_from(shift).map_err(|_| ScalarError::NumericLimit)?;
            n <<= bits;
        }
        if bits(&n) > limits.input_bits || bits(&d) > limits.input_bits {
            return Err(ScalarError::NumericLimit);
        }
        Self::from_canonical(BigRational::new(n, d), limits)
    }

    fn bits(&self) -> (u64, u64) {
        (bits(self.0.numer()), bits(self.0.denom()))
    }
}

fn bits(value: &BigInt) -> u64 {
    value.bits()
}

fn preflight_sum(a: u64, b: u64, extra: u64, scratch_bits: u64) -> Result<(), ScalarError> {
    let total = a
        .checked_add(b)
        .and_then(|v| v.checked_add(extra))
        .ok_or(ScalarError::NumericLimit)?;
    if total > scratch_bits {
        return Err(ScalarError::NumericLimit);
    }
    Ok(())
}

fn is_canonical_integer_token(text: &str, allow_negative: bool) -> bool {
    let digits = if allow_negative {
        text.strip_prefix('-').unwrap_or(text)
    } else {
        if text.starts_with('-') {
            return false;
        }
        text
    };
    if digits.is_empty() || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return false;
    }
    if text.starts_with('-') && digits == "0" {
        return false;
    }
    digits.len() == 1 || !digits.starts_with('0')
}

fn parse_bigint(text: &str) -> Result<BigInt, ScalarError> {
    // Conservative cap on raw decimal text before BigInt parsing/gcd; the
    // configured input_bits cap is applied in Rational::new.
    if text.len() > 512 {
        return Err(ScalarError::NumericLimit);
    }
    text.parse::<BigInt>()
        .map_err(|_| ScalarError::InvalidRational)
}

/// Nonnegative exact integer tick.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd, Hash)]
pub struct Tick(pub u64);

impl Tick {
    pub fn checked_add(self, delta: u64) -> Option<Self> {
        self.0.checked_add(delta).map(Self)
    }

    pub fn checked_sub(self, delta: u64) -> Option<Self> {
        self.0.checked_sub(delta).map(Self)
    }

    pub fn as_time(
        self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Time, ScalarError> {
        Time::from_tick(self, limits, budget)
    }
}

/// Exact nonnegative finite time.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct Time(Rational);

impl fmt::Display for Time {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0)
    }
}

impl Time {
    pub fn zero() -> Self {
        Self(Rational::zero())
    }

    pub fn new(
        value: Rational,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        budget.charge(BudgetCounter::ScalarComparisons)?;
        if value.is_negative() {
            return Err(ScalarError::InvalidWindow);
        }
        // Check value <= max_absolute_tick as numer <= denom * max_absolute_tick.
        let (_, db) = value.bits();
        preflight_sum(db, 64, 0, limits.scratch_bits)?;
        let upper = value.denom() * BigInt::from(limits.max_absolute_tick);
        if value.numer() > &upper {
            return Err(ScalarError::NumericLimit);
        }
        Ok(Self(value))
    }

    pub fn from_tick(
        tick: Tick,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        if tick.0 > limits.max_absolute_tick {
            return Err(ScalarError::NumericLimit);
        }
        let value = Rational::from_u64(tick.0, limits, budget)?;
        Ok(Self(value))
    }

    pub fn as_rational(&self) -> &Rational {
        &self.0
    }

    pub fn is_zero(&self) -> bool {
        self.0.is_zero()
    }

    pub fn checked_add(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        let sum = self.0.add(&rhs.0, limits, budget)?;
        Self::new(sum, limits, budget)
    }

    /// Signed time difference; the result may be negative.
    pub fn checked_sub(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Rational, ScalarError> {
        self.0.sub(&rhs.0, limits, budget)
    }
}

/// Finite time or the distinct `Forever` sentinel.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub enum TimeEnd {
    Finite(Time),
    Forever,
}

impl TimeEnd {
    pub fn is_forever(&self) -> bool {
        matches!(self, Self::Forever)
    }

    pub fn as_finite(&self) -> Option<&Time> {
        match self {
            Self::Finite(time) => Some(time),
            Self::Forever => None,
        }
    }
}

/// Closed finite time window `[start, end]`, including singleton windows.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct TimeWindow {
    start: Time,
    end: Time,
}

impl fmt::Display for TimeWindow {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "[{}, {}]", self.start, self.end)
    }
}

impl TimeWindow {
    pub fn new(
        start: Time,
        end: Time,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ModelError> {
        if start
            .as_rational()
            .cmp_checked(end.as_rational(), limits, budget)?
            == Ordering::Greater
        {
            return Err(ModelError::InvalidWindow);
        }
        Ok(Self { start, end })
    }

    pub fn singleton(time: Time) -> Self {
        Self {
            start: time.clone(),
            end: time,
        }
    }

    pub(crate) fn from_ordered(start: Time, end: Time) -> Self {
        Self { start, end }
    }

    pub fn start(&self) -> &Time {
        &self.start
    }

    pub fn end(&self) -> &Time {
        &self.end
    }

    pub fn is_singleton(&self) -> bool {
        self.start == self.end
    }

    pub fn contains(
        &self,
        time: &Time,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<bool, ScalarError> {
        Ok(time
            .as_rational()
            .cmp_checked(self.start.as_rational(), limits, budget)?
            != Ordering::Less
            && time
                .as_rational()
                .cmp_checked(self.end.as_rational(), limits, budget)?
                != Ordering::Greater)
    }

    pub fn intersect(
        &self,
        other: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Option<Self>, ScalarError> {
        let start = self
            .start
            .as_rational()
            .max_checked(other.start.as_rational(), limits, budget)?
            .clone();
        let end = self
            .end
            .as_rational()
            .min_checked(other.end.as_rational(), limits, budget)?
            .clone();
        if start.cmp_checked(&end, limits, budget)? == Ordering::Greater {
            return Ok(None);
        }
        Ok(Some(Self {
            start: Time(start),
            end: Time(end),
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diagnostics::BudgetLimits;

    fn limits() -> NumericLimits {
        NumericLimits::default()
    }

    fn budget() -> WorkBudget {
        WorkBudget::new(BudgetLimits::default())
    }

    fn r(text: &str, limits: &NumericLimits, budget: &mut WorkBudget) -> Rational {
        Rational::parse_canonical(text, limits, budget).unwrap()
    }

    #[test]
    fn canonical_addition_and_counters() {
        let mut b = budget();
        let a = r("1/3", &limits(), &mut b);
        let c = r("1/6", &limits(), &mut b);
        let sum = a.add(&c, &limits(), &mut b).unwrap();
        assert_eq!(sum.to_canonical_string(), "1/2");
        assert_eq!(b.counters().scalar_ops, 3);
        assert_eq!(b.counters().scalar_normalizations, 3);
        assert_eq!(b.counters().scalar_comparisons, 0);
    }

    #[test]
    fn all_exact_operations() {
        let mut b = budget();
        let l = limits();
        let a = r("-2/3", &l, &mut b);
        let c = r("3/5", &l, &mut b);
        assert_eq!(
            a.add(&c, &l, &mut b).unwrap().to_canonical_string(),
            "-1/15"
        );
        assert_eq!(
            a.sub(&c, &l, &mut b).unwrap().to_canonical_string(),
            "-19/15"
        );
        assert_eq!(a.mul(&c, &l, &mut b).unwrap().to_canonical_string(), "-2/5");
        assert_eq!(
            a.div(&c, &l, &mut b).unwrap().to_canonical_string(),
            "-10/9"
        );
        assert_eq!(a.neg(&l, &mut b).unwrap().to_canonical_string(), "2/3");
        assert_eq!(a.cmp_checked(&c, &l, &mut b).unwrap(), Ordering::Less);
        assert_eq!(Rational::zero().to_canonical_string(), "0/1");
        assert_eq!(Rational::one().to_canonical_string(), "1/1");
        assert_eq!(
            a.div(&Rational::zero(), &l, &mut b),
            Err(ScalarError::InvalidRational)
        );
    }

    #[test]
    fn rejects_noncanonical_strings() {
        let mut b = budget();
        let l = limits();
        for bad in [
            "1", "1/0", "1/-2", "2/4", "0/2", "-0/1", "01/2", "1/02", "-01/3", "1/2/3", "+1/2",
            "1 /2", "", "-1/0",
        ] {
            assert_eq!(
                Rational::parse_canonical(bad, &l, &mut b),
                Err(ScalarError::InvalidRational),
                "accepted {bad}"
            );
        }
        assert_eq!(
            Rational::parse_canonical("-3/7", &l, &mut b)
                .unwrap()
                .to_canonical_string(),
            "-3/7"
        );
    }

    #[test]
    fn input_and_canonical_bit_limits() {
        let mut b = budget();
        let small = NumericLimits::new(4, 8, 16).unwrap();
        assert_eq!(
            Rational::parse_canonical("17/1", &small, &mut b),
            Err(ScalarError::NumericLimit)
        );
        assert_eq!(
            Rational::parse_canonical("1/8", &small, &mut b)
                .unwrap()
                .to_canonical_string(),
            "1/8"
        );
        // Raw numerator exceeding canonical_bits is rejected after normalization.
        let huge = BigInt::from(1u64) << 20;
        assert_eq!(
            Rational::new(huge, BigInt::one(), &small, &mut b),
            Err(ScalarError::NumericLimit)
        );
        // Preflight scratch bound: denominator product for 1/8 + 1/8 needs
        // 4+4=8 bits, which exceeds scratch_bits=7.
        let tight = NumericLimits::new(4, 7, 7).unwrap();
        let a = Rational::parse_canonical("1/8", &tight, &mut b).unwrap();
        assert_eq!(a.add(&a, &tight, &mut b), Err(ScalarError::NumericLimit));
    }

    #[test]
    fn budget_exhaustion_leaves_counters_unchanged() {
        let mut b = WorkBudget::new(BudgetLimits {
            scalar_ops: 1,
            scalar_normalizations: 10,
            ..BudgetLimits::zero()
        });
        let l = limits();
        let a = r("1/2", &l, &mut b);
        assert_eq!(b.counters().scalar_ops, 1);
        assert_eq!(b.counters().scalar_normalizations, 1);
        assert_eq!(a.add(&a, &l, &mut b), Err(ScalarError::BudgetExhausted));
        // Op counter charges before normalization; no counter changes.
        assert_eq!(b.counters().scalar_ops, 1);
        assert_eq!(b.counters().scalar_normalizations, 1);
        assert_eq!(a.add(&a, &l, &mut b), Err(ScalarError::BudgetExhausted));
        assert_eq!(b.counters().scalar_ops, 1);
        assert_eq!(
            a.cmp_checked(&a, &l, &mut b),
            Err(ScalarError::BudgetExhausted)
        );
        assert_eq!(b.counters().scalar_comparisons, 0);
    }

    #[test]
    fn time_bounds_and_windows() {
        let mut b = budget();
        let l = NumericLimits::default().with_max_absolute_tick(10);
        let zero = Tick(0).as_time(&l, &mut b).unwrap();
        let ten = Tick(10).as_time(&l, &mut b).unwrap();
        assert!(zero.is_zero());
        assert_eq!(ten.to_string(), "10/1");
        assert_eq!(Tick(11).as_time(&l, &mut b), Err(ScalarError::NumericLimit));
        assert_eq!(
            Time::new(
                Rational::parse_canonical("-1/1", &l, &mut b).unwrap(),
                &l,
                &mut b
            ),
            Err(ScalarError::InvalidWindow)
        );
        let w = TimeWindow::new(zero.clone(), ten.clone(), &l, &mut b).unwrap();
        assert!(!w.is_singleton());
        assert!(w.contains(&zero, &l, &mut b).unwrap());
        let s = TimeWindow::singleton(ten.clone());
        assert!(s.is_singleton());
        assert_eq!(w.intersect(&s, &l, &mut b).unwrap(), Some(s.clone()));
        assert_eq!(s.start(), &ten);
        assert_eq!(s.end(), &ten);
        assert_eq!(
            TimeWindow::new(ten.clone(), zero.clone(), &l, &mut b),
            Err(ModelError::InvalidWindow)
        );
        assert_eq!(
            ten.checked_sub(&zero, &l, &mut b)
                .unwrap()
                .to_canonical_string(),
            "10/1"
        );
        assert_eq!(
            zero.checked_sub(&ten, &l, &mut b)
                .unwrap()
                .to_canonical_string(),
            "-10/1"
        );
        assert!(!TimeEnd::Finite(ten).is_forever());
        assert!(TimeEnd::Forever.is_forever());
    }

    #[test]
    fn max_tick_is_inclusive() {
        let mut b = budget();
        let l = NumericLimits::default();
        let t = Tick(u64::MAX).as_time(&l, &mut b).unwrap();
        assert_eq!(
            t.as_rational().to_canonical_string(),
            "18446744073709551615/1"
        );
        assert_eq!(Tick(u64::MAX).checked_add(1), None);
    }
}
