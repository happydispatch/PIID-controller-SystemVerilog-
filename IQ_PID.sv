`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: JINR, FLNR
// Engineer: Vybornov A.S.
// 
// Create Date: 03.09.2025 15:29:08
// Design Name: 
// Module Name: IQ_PID
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.9 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////


module IQ_PID #(
    parameter DATA_WIDTH = 24
)(
    input  logic                         clk,
    input  logic                         PID_ON,
    input  logic                         s_data_valid,
    input  logic                         aresetn,
    input  logic signed [DATA_WIDTH-1:0] setpoint,        // 1.23
    input  logic signed [DATA_WIDTH-1:0] feedback_filt,   // 1.23
    input  logic signed [DATA_WIDTH-1:0] feedback,        // 1.23
    input  logic signed [DATA_WIDTH  :0] Kp,              // 7.18 
    input  logic signed [DATA_WIDTH  :0] Ki,              // 2.23
    input  logic signed [DATA_WIDTH  :0] Ki2,             // 1.24
    input  logic signed [DATA_WIDTH  :0] Kd,              // 13.12
    output logic signed [DATA_WIDTH-1:0] result           // 1.23
);
    // Internal signals
    localparam signed  RANGE = 1_677_721*2; // 1_677_721 = 10% each directions = 20% total
    logic signed [DATA_WIDTH-1:0] error         = 0;
    logic signed [DATA_WIDTH-1:0] error_filt    = 0;
    logic signed [DATA_WIDTH-1:0] error_filt_r  = 0;
    logic signed [DATA_WIDTH-1:0] prev_error    = 0;
                          logic signed [DATA_WIDTH  -1:0]  I_r     = 0;
    (* use_dsp = "yes" *) logic signed [DATA_WIDTH*2-1:0]  I_pre   = 0;
    (* use_dsp = "yes" *) logic signed [DATA_WIDTH*2-1:0]  I_2_pre = 0;
    (* use_dsp = "yes" *) logic signed [DATA_WIDTH*2-1:0]  I       = 0;
    (* use_dsp = "yes" *) logic signed [DATA_WIDTH*2-1:0]  I_2     = 0;
    (* use_dsp = "yes" *) logic signed [DATA_WIDTH*2-1:0]  D       = 0;
    (* use_dsp = "yes" *) logic signed [DATA_WIDTH*2-1:0]  P       = 0;
    logic signed [DATA_WIDTH-1:0]  u1 = 0;
    logic signed [DATA_WIDTH-1:0]  u2 = 0;
    logic signed [DATA_WIDTH-1:0]  u  = 0;
    logic signed [DATA_WIDTH-1:0]  diff  = 0;
    
    // Coeffs regs for 10 ---> 250 MHz
    logic signed [DATA_WIDTH  :0] Kp_r  = 0;
    logic signed [DATA_WIDTH  :0] Ki_r  = 0;
    logic signed [DATA_WIDTH  :0] Ki2_r = 0;
    logic signed [DATA_WIDTH  :0] Kd_r  = 0; 
    
    always_ff @(posedge clk or negedge aresetn) begin
        //Calculate error
        if (~aresetn) begin
            Kp_r  <= 0;
            Ki_r  <= 0;
            Ki2_r <= 0;
            Kd_r  <= 0;
        end else begin
            Kp_r  <= Kp ;
            Ki_r  <= Ki ;
            Ki2_r <= Ki2;
            Kd_r  <= Kd ;
        end
    end
    
    always_ff @(posedge clk or negedge aresetn) begin
        //Calculate error
        if (~aresetn) begin
            error_filt    <= '0;
            error_filt_r  <= '0;
            error         <= '0;
            I_pre         <= '0;
            I_r           <= '0;
            I_2_pre       <= '0;
            prev_error    <= '0;
            diff          <= '0;
        end else begin
            error_filt   <= setpoint - feedback_filt;
            error_filt_r <= error_filt;
            error        <= setpoint - feedback;
            I_pre        <= Ki_r * error;
            I_r          <= I[DATA_WIDTH*2-1:DATA_WIDTH];
            I_2_pre      <= Ki2_r * I_r;
            prev_error   <= error_filt;
            diff         <= error_filt - prev_error;
        end
    end
    
    always_ff @(posedge clk or negedge aresetn) begin
        if (~aresetn | ~PID_ON) begin
            I     <= 0;
            I_2   <= 0;
        end else begin
            // Calculate the proportional component
            P <= Kp_r * error_filt_r;
            // Calculate the integral component
            if (u > RANGE)
                (* use_dsp = "yes" *) I <= I - 34_000_000;
            else if (u < $signed(~RANGE))
                (* use_dsp = "yes" *) I <= I + 34_000_000;
            else 
                (* use_dsp = "yes" *) I <= I + I_pre;
            // Calculate the 2-nd order integral component  
            if (u > RANGE)
                (* use_dsp = "yes" *) I_2 <= I_2 - 34_000_000;
            else if (u < $signed(~RANGE))
                (* use_dsp = "yes" *) I_2 <= I_2 + 34_000_000;
            else 
                (* use_dsp = "yes" *) I_2 <= I_2 + I_2_pre;
            // Calculate the derivative component
            D <= Kd_r * diff;
        end
    end
    
    always_ff @(posedge clk or negedge aresetn) begin
        if (~aresetn)
            result <= '0;// Reset logic generally specific to application
        else if (~PID_ON)
            result <= setpoint;
        else begin
            u1 <= ($signed((DATA_WIDTH*2)'(I + I_2)))>>>DATA_WIDTH;
            u2 <= $signed(D>>>12) + $signed(P>>>18);
            u  <= u1 + u2;
            if (u > RANGE)  // + 10%
                result <= setpoint + RANGE;
            else if (u < $signed(~RANGE)) // - 10
                result <= setpoint - RANGE;
            else
                result <= setpoint + u;
        end
    end
endmodule
