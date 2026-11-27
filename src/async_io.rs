use embedded_io::ReadExactError;
use embedded_io_async::{Read, Write};

use crate::{
    ACTIVE_MODE_RESPONSE, Error, MN1, MN2, OUTPUT_FRAME_SIZE, OutputFrame, PASSIVE_MODE_RESPONSE,
    PmsX003Sensor, RESPONSE_FRAME_SIZE, Response, SLEEP_RESPONSE, create_command,
};

impl<UART> PmsX003Sensor<UART>
where
    UART: Read + Write,
{
    /// Reads the next sensor measurement.
    ///
    /// Cancelling this future may discard a partial frame. A subsequent read
    /// scans for a new header. In passive mode, another request may be needed.
    pub async fn read_async(&mut self) -> Result<OutputFrame, Error<UART::Error>> {
        OutputFrame::from_buffer(&self.read_from_device_async::<OUTPUT_FRAME_SIZE>().await?)
    }

    /// Puts the sensor into sleep mode.
    pub async fn sleep_async(&mut self) -> Result<(), Error<UART::Error>> {
        self.send_cmd_async(&create_command(0xe4, 0)).await?;
        self.receive_response_async(SLEEP_RESPONSE).await
    }

    /// Wakes the sensor.
    pub async fn wake_async(&mut self) -> Result<(), Error<UART::Error>> {
        self.send_cmd_async(&create_command(0xe4, 1)).await
    }

    /// Enables passive reporting mode.
    pub async fn passive_async(&mut self) -> Result<(), Error<UART::Error>> {
        self.send_cmd_async(&create_command(0xe1, 0)).await?;
        self.receive_response_async(PASSIVE_MODE_RESPONSE).await
    }

    /// Enables active reporting mode.
    pub async fn active_async(&mut self) -> Result<(), Error<UART::Error>> {
        self.send_cmd_async(&create_command(0xe1, 1)).await?;
        self.receive_response_async(ACTIVE_MODE_RESPONSE).await
    }

    /// Requests a measurement in passive mode.
    pub async fn request_async(&mut self) -> Result<(), Error<UART::Error>> {
        self.send_cmd_async(&create_command(0xe2, 0)).await
    }

    async fn read_from_device_async<const N: usize>(
        &mut self,
    ) -> Result<[u8; N], Error<UART::Error>> {
        let map_read_error = |error| {
            Error::Read(match error {
                embedded_io_async::ReadExactError::UnexpectedEof => ReadExactError::UnexpectedEof,
                embedded_io_async::ReadExactError::Other(error) => ReadExactError::Other(error),
            })
        };

        let mut saw_first = false;
        let mut byte = [0];
        loop {
            self.uart
                .read_exact(&mut byte)
                .await
                .map_err(map_read_error)?;
            if saw_first && byte[0] == MN2 {
                break;
            }
            saw_first = byte[0] == MN1;
        }

        let mut frame = [0; N];
        frame[..2].copy_from_slice(&[MN1, MN2]);
        self.uart
            .read_exact(&mut frame[2..])
            .await
            .map_err(map_read_error)?;
        Ok(frame)
    }

    async fn send_cmd_async(&mut self, command: &[u8]) -> Result<(), Error<UART::Error>> {
        self.uart.write_all(command).await.map_err(Error::Write)?;
        self.uart.flush().await.map_err(Error::Write)
    }

    async fn receive_response_async(
        &mut self,
        expected_response: Response,
    ) -> Result<(), Error<UART::Error>> {
        if self.read_from_device_async::<RESPONSE_FRAME_SIZE>().await? == expected_response {
            Ok(())
        } else {
            Err(Error::IncorrectResponse)
        }
    }
}

#[cfg(test)]
mod tests {
    use core::{
        future::Future,
        pin::pin,
        task::{Context, Poll, Waker},
    };

    use embedded_io_async::{ErrorKind, ErrorType};

    use super::*;

    struct MockUart<const N: usize> {
        input: [u8; N],
        read_offset: usize,
        max_read: usize,
        output: [u8; 16],
        output_len: usize,
        flushes: usize,
    }

    impl<const N: usize> MockUart<N> {
        fn new(input: [u8; N], max_read: usize) -> Self {
            Self {
                input,
                read_offset: 0,
                max_read,
                output: [0; 16],
                output_len: 0,
                flushes: 0,
            }
        }
    }

    impl<const N: usize> ErrorType for MockUart<N> {
        type Error = ErrorKind;
    }

    impl<const N: usize> Read for MockUart<N> {
        async fn read(&mut self, buffer: &mut [u8]) -> Result<usize, Self::Error> {
            let remaining = N - self.read_offset;
            let count = remaining.min(buffer.len()).min(self.max_read);
            buffer[..count]
                .copy_from_slice(&self.input[self.read_offset..self.read_offset + count]);
            self.read_offset += count;
            Ok(count)
        }
    }

    impl<const N: usize> Write for MockUart<N> {
        async fn write(&mut self, buffer: &[u8]) -> Result<usize, Self::Error> {
            let end = self.output_len + buffer.len();
            self.output[self.output_len..end].copy_from_slice(buffer);
            self.output_len = end;
            Ok(buffer.len())
        }

        async fn flush(&mut self) -> Result<(), Self::Error> {
            self.flushes += 1;
            Ok(())
        }
    }

    fn run<F: Future>(future: F) -> F::Output {
        let mut future = pin!(future);
        let mut context = Context::from_waker(Waker::noop());
        match future.as_mut().poll(&mut context) {
            Poll::Ready(output) => output,
            Poll::Pending => panic!("mock future unexpectedly pending"),
        }
    }

    fn measurement_frame() -> [u8; OUTPUT_FRAME_SIZE] {
        let mut frame = [0; OUTPUT_FRAME_SIZE];
        frame[0] = MN1;
        frame[1] = MN2;
        frame[2..4].copy_from_slice(&28_u16.to_be_bytes());
        frame[4..6].copy_from_slice(&12_u16.to_be_bytes());
        frame[6..8].copy_from_slice(&34_u16.to_be_bytes());

        let checksum = frame[..OUTPUT_FRAME_SIZE - 2]
            .iter()
            .map(|byte| *byte as u16)
            .sum::<u16>();
        frame[OUTPUT_FRAME_SIZE - 2..].copy_from_slice(&checksum.to_be_bytes());
        frame
    }

    #[test]
    fn reads_fragmented_frame_after_overlapping_header() {
        let frame = measurement_frame();
        let mut input = [0; OUTPUT_FRAME_SIZE + 2];
        input[..2].copy_from_slice(&[0, MN1]);
        input[2..].copy_from_slice(&frame);
        let mut uart = MockUart::new(input, 3);

        let output = run(PmsX003Sensor::new(&mut uart).read_async()).unwrap();

        assert_eq!(output.pm1_0, 12);
        assert_eq!(output.pm2_5, 34);
    }

    #[test]
    fn request_writes_and_flushes_command() {
        let mut uart = MockUart::new([], 1);
        run(PmsX003Sensor::new(&mut uart).request_async()).unwrap();

        assert_eq!(
            &uart.output[..uart.output_len],
            &[0x42, 0x4d, 0xe2, 0, 0, 1, 0x71]
        );
        assert_eq!(uart.flushes, 1);
    }

    #[test]
    fn passive_mode_accepts_its_response() {
        let response = [MN1, MN2, 0, 4, 0xe1, 0, 1, 0x74];
        let mut uart = MockUart::new(response, 2);
        run(PmsX003Sensor::new(&mut uart).passive_async()).unwrap();

        assert_eq!(
            &uart.output[..uart.output_len],
            &[0x42, 0x4d, 0xe1, 0, 0, 1, 0x70]
        );
    }
}
