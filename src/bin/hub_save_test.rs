//! Finds out when the BNO085 will save its calibration to flash.
//!
//! `imu_cal` always has the save refused with status 4, which CEVA does not
//! document. This asks for the same save in four states, with the device
//! left still, and prints what the hub answers to each:
//!
//! 1. straight after boot, before any report is running,
//! 2. after 30 s of reports with accelerometer and gyroscope calibration on,
//! 3. straight after clearing the calibration, as `imu_cal` does,
//! 4. 30 s after that clear.
//!
//! If every one is refused, the hub will not write its flash at all; if only
//! the ones after a clear are, the clear is why `imu_cal`'s saves fail.

#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use embassy_executor::Spawner;
use embassy_time::{Delay, Duration, Instant, Timer, with_timeout};
use esp_hal::Async;
use esp_hal::clock::CpuClock;
use esp_hal::gpio::{Input, InputConfig, Level, Output, OutputConfig, Pull};
use esp_hal::spi::Mode as SpiMode;
use esp_hal::spi::master::{Config as SpiConfig, Spi};
use esp_hal::time::Rate;
use esp_hal::timer::timg::TimerGroup;
use ping_capstone::bno085::{Bno085, SensorId, SpiTransport};
use ping_capstone::constants::{
    HEAP_SIZE, IMU_SILENCE, IMU_SPI_FREQUENCY_KHZ, MAG_REPORT_INTERVAL_US,
};
use ping_capstone::{board_bus, board_pin};
use rtt_target::rprintln;

#[panic_handler]
fn panic(panic_info: &core::panic::PanicInfo) -> ! {
    rprintln!("{}", panic_info);
    loop {}
}

extern crate alloc;

esp_bootloader_esp_idf::esp_app_desc!();

type Imu = Bno085<
    SpiTransport<
        Spi<'static, Async>,
        Output<'static>,
        Input<'static>,
        Output<'static>,
        Output<'static>,
    >,
    Delay,
>;

/// How long the hub runs between enabling its reports and a save.
const SETTLE: Duration = Duration::from_secs(30);

#[allow(
    clippy::large_stack_frames,
    reason = "these futures live inside main's task future, in a static pool, not on the stack"
)]
#[esp_rtos::main]
async fn main(_spawner: Spawner) -> ! {
    rtt_target::rtt_init_print!();

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: HEAP_SIZE);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    let sw_interrupt =
        esp_hal::interrupt::software::SoftwareInterruptControl::new(peripherals.SW_INTERRUPT);
    esp_rtos::start(timg0.timer0, sw_interrupt.software_interrupt0);

    let spi = Spi::new(
        board_bus!(peripherals.IMU_SPI),
        SpiConfig::default()
            .with_frequency(Rate::from_khz(IMU_SPI_FREQUENCY_KHZ))
            .with_mode(SpiMode::_3),
    )
    .expect("Failed to configure SPI")
    .with_sck(board_pin!(peripherals.IMU_SCK))
    .with_mosi(board_pin!(peripherals.IMU_MOSI))
    .with_miso(board_pin!(peripherals.IMU_MISO))
    .into_async();
    let transport = SpiTransport::new(
        spi,
        Output::new(
            board_pin!(peripherals.IMU_CS),
            Level::High,
            OutputConfig::default(),
        ),
        Input::new(
            board_pin!(peripherals.IMU_INT),
            InputConfig::default().with_pull(Pull::Up),
        ),
        Output::new(
            board_pin!(peripherals.IMU_WAKE),
            Level::High,
            OutputConfig::default(),
        ),
        Output::new(
            board_pin!(peripherals.IMU_RESET),
            Level::High,
            OutputConfig::default(),
        ),
    );
    let mut imu: Imu = Bno085::new(transport, Delay);

    rprintln!("Leave the device still for the whole test, about a minute and a half.");
    match imu.init().await {
        Ok(id) => rprintln!("BNO085 up: {:?}", id),
        Err(error) => {
            rprintln!("BNO085 bring-up failed: {:?}", error);
            halt().await;
        }
    }

    let fresh = save(&mut imu, "1. straight after boot").await;

    if let Err(why) = start_reports(&mut imu).await {
        rprintln!("Could not start reports: {}", why);
        halt().await;
    }
    drain_for(&mut imu, SETTLE).await;
    let settled = save(&mut imu, "2. after 30 s running").await;

    if imu.clear_calibration().await.is_err() {
        rprintln!("The hub refused to clear its calibration");
        halt().await;
    }
    if let Err(why) = start_reports(&mut imu).await {
        rprintln!("Could not start reports after the clear: {}", why);
        halt().await;
    }
    let cleared = save(&mut imu, "3. straight after a clear").await;
    drain_for(&mut imu, SETTLE).await;
    let cleared_settled = save(&mut imu, "4. 30 s after a clear").await;

    rprintln!("---- summary");
    let verdict = match (fresh || settled, cleared || cleared_settled) {
        (false, false) => {
            "every save refused: the hub will not write its flash at all here \
             (suspect its supply during the write, or the part itself)"
        }
        (true, false) => "saves work until a clear: the clear is why imu_cal's saves fail",
        (true, true) => "saves work: imu_cal's failure was its timing",
        (false, true) => "saves work only after a clear: unexpected, worth a second run",
    };
    rprintln!("{}", verdict);
    halt().await
}

/// Asks the hub to save, and says what it answered. True if it saved.
#[allow(
    clippy::large_stack_frames,
    reason = "these futures live inside main's task future, in a static pool, not on the stack"
)]
async fn save(imu: &mut Imu, when: &str) -> bool {
    match imu.save_calibration().await {
        Ok(()) => {
            rprintln!("{}: save accepted", when);
            true
        }
        Err(error) => {
            rprintln!("{}: save refused: {:?}", when, error);
            false
        }
    }
}

/// Turns on the calibration and reports `imu_cal` runs with.
#[allow(
    clippy::large_stack_frames,
    reason = "these futures live inside main's task future, in a static pool, not on the stack"
)]
async fn start_reports(imu: &mut Imu) -> Result<(), &'static str> {
    imu.configure_calibration(true, true, false)
        .await
        .map_err(|_| "calibrate refused")?;
    imu.enable_report(SensorId::Accelerometer, MAG_REPORT_INTERVAL_US)
        .await
        .map_err(|_| "accelerometer report refused")?;
    imu.enable_report(SensorId::MagneticFieldUncalibrated, MAG_REPORT_INTERVAL_US)
        .await
        .map_err(|_| "magnetometer report refused")
}

/// Reads and drops reports for `period`, so the hub's queue keeps moving.
#[allow(
    clippy::large_stack_frames,
    reason = "these futures live inside main's task future, in a static pool, not on the stack"
)]
async fn drain_for(imu: &mut Imu, period: Duration) {
    let end = Instant::now() + period;
    let mut events: u32 = 0;
    while Instant::now() < end {
        match imu.read_event().await {
            Ok(Some(_)) => events += 1,
            Ok(None) => match with_timeout(IMU_SILENCE, imu.wait_for_data()).await {
                Ok(Ok(())) => {}
                Ok(Err(error)) => rprintln!("BNO085 wait failed: {:?}", error),
                Err(_) => rprintln!("BNO085 went quiet"),
            },
            Err(error) => {
                rprintln!("BNO085 read failed: {:?}", error);
                Timer::after(Duration::from_millis(100)).await;
            }
        }
    }
    rprintln!("({} reports in {} s)", events, period.as_secs());
}

async fn halt() -> ! {
    loop {
        Timer::after(Duration::from_secs(1)).await;
    }
}
