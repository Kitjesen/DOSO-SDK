use crate::{rpc, DosoClient, Error, Result};

use super::Motion;

fn parse_speed_mode(raw: i32) -> Result<rpc::SpeedMode> {
    rpc::SpeedMode::try_from(raw)
        .map_err(|_| Error::invalid(format!("unknown speed mode value {raw}")))
}

impl Motion<'_> {
    /// Read the active locomotion speed mode (`NORMAL` uses policy `command_limits`; `HIGH` up to 2.5 m/s).
    pub async fn speed_mode(&self) -> Result<rpc::SpeedMode> {
        let status = DosoClient::read(
            rpc::motion_client::MotionClient::new(self.0.channel.clone())
                .speed_mode(self.0.request(rpc::Empty {}))
                .await,
        )?;
        parse_speed_mode(status.mode)
    }

    /// Set the active locomotion speed mode (`NORMAL` or `HIGH`).
    pub async fn set_speed_mode(
        &self,
        mode: rpc::SpeedMode,
        request_id: Option<&str>,
    ) -> Result<rpc::SpeedMode> {
        let command = self.0.command(request_id)?;
        let id = command.request_id.clone();
        let status = rpc::motion_client::MotionClient::new(self.0.channel.clone())
            .set_speed_mode(self.0.request(rpc::SetSpeedModeRequest {
                command: Some(command),
                mode: mode as i32,
            }))
            .await
            .map(tonic::Response::into_inner)
            .map_err(|e| Error::rpc(e, Some(&id)))?;
        parse_speed_mode(status.mode)
    }
}
