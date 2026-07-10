`timescale 1ns/1ps

module filter_tb();
    parameter integer DATA_WIDTH = 14;
    parameter integer CLK_PERIOD = 10;

    localparam integer SAMPLE_FRAC  = DATA_WIDTH - 1;
    localparam integer WEIGHT_WIDTH = 12;
    localparam integer WEIGHT_FRAC  = 11;
    localparam integer GUARD_BITS   = 2;
    localparam integer ACC_WIDTH    = DATA_WIDTH + GUARD_BITS;

    logic tb_result = 1;
    integer tb_sent = 0;
    integer tb_checked = 0;

    reg clk, rst;
    reg [11:0] weights [4];
    reg bypass;

    axis_if #(.DATA_WIDTH(DATA_WIDTH)) input_axis();
    axis_if #(.DATA_WIDTH(DATA_WIDTH)) output_axis();

    filter #(
        .DATA_WIDTH(DATA_WIDTH)
    ) filter (
        .clk(clk), .rst(rst),
        .weights(weights), .bypass(bypass),
        .input_axis (input_axis),
        .output_axis(output_axis)
    );

    initial clk = 0;
    always #(CLK_PERIOD/2) clk = ~clk;

    // ------------------------------------------------------------------
    // Bit-exact reference model (mirrors the fixed-point math in filter.sv)
    // ------------------------------------------------------------------
    function automatic signed [DATA_WIDTH-1:0] sat_sample(input signed [2*DATA_WIDTH-1:0] v);
        localparam signed [DATA_WIDTH-1:0] MAXV = {1'b0, {(DATA_WIDTH-1){1'b1}}};
        localparam signed [DATA_WIDTH-1:0] MINV = {1'b1, {(DATA_WIDTH-1){1'b0}}};
        begin
            if (v > MAXV)      sat_sample = MAXV;
            else if (v < MINV) sat_sample = MINV;
            else               sat_sample = v[DATA_WIDTH-1:0];
        end
    endfunction

    function automatic signed [ACC_WIDTH-1:0] sat_acc(input signed [WEIGHT_WIDTH+DATA_WIDTH-1:0] v);
        localparam signed [ACC_WIDTH-1:0] MAXV = {1'b0, {(ACC_WIDTH-1){1'b1}}};
        localparam signed [ACC_WIDTH-1:0] MINV = {1'b1, {(ACC_WIDTH-1){1'b0}}};
        begin
            if (v > MAXV)      sat_acc = MAXV;
            else if (v < MINV) sat_acc = MINV;
            else               sat_acc = v[ACC_WIDTH-1:0];
        end
    endfunction

    function automatic signed [DATA_WIDTH-1:0] sat_out(input signed [ACC_WIDTH+1:0] v);
        localparam signed [DATA_WIDTH-1:0] MAXV = {1'b0, {(DATA_WIDTH-1){1'b1}}};
        localparam signed [DATA_WIDTH-1:0] MINV = {1'b1, {(DATA_WIDTH-1){1'b0}}};
        begin
            if (v > MAXV)      sat_out = MAXV;
            else if (v < MINV) sat_out = MINV;
            else               sat_out = v[DATA_WIDTH-1:0];
        end
    endfunction

    function automatic signed [DATA_WIDTH-1:0] model(
        input signed [DATA_WIDTH-1:0] x0, x1,
        input signed [WEIGHT_WIDTH-1:0] w0, w1, w2, w3,
        input logic byp
    );
        reg signed [DATA_WIDTH-1:0] x0_sq, x1_sq, x0_cube, x1_cube;
        reg signed [ACC_WIDTH-1:0] t0, t1, t2, t3;
        begin
            if (byp) begin
                model = x0;
            end else begin
                x0_sq   = sat_sample(x0 * x0 >>> SAMPLE_FRAC);
                x1_sq   = sat_sample(x1 * x1 >>> SAMPLE_FRAC);
                x0_cube = sat_sample(x0_sq * x0 >>> SAMPLE_FRAC);
                x1_cube = sat_sample(x1_sq * x1 >>> SAMPLE_FRAC);

                t0 = sat_acc(w0 * x0     >>> WEIGHT_FRAC);
                t1 = sat_acc(w1 * x1     >>> WEIGHT_FRAC);
                t2 = sat_acc(w2 * x0_cube >>> WEIGHT_FRAC);
                t3 = sat_acc(w3 * x1_cube >>> WEIGHT_FRAC);

                model = sat_out($signed(t0) + $signed(t1) + $signed(t2) + $signed(t3));
            end
        end
    endfunction

    function automatic signed [11:0] to_q11(input real val);
        to_q11 = signed'(32'($floor(val * (2.0**WEIGHT_FRAC) + 0.5)));
    endfunction

    function automatic signed [DATA_WIDTH-1:0] to_qs(input real val);
        to_qs = signed'(32'($floor(val * (2.0**SAMPLE_FRAC) + 0.5)));
    endfunction

    // ------------------------------------------------------------------
    // Expected-output queue: pushed (from send_val, using the value it is
    // about to transfer) in the exact order transfers are issued, popped
    // and compared when the corresponding result comes out on output_axis.
    // Transfers on a single AXI-Stream channel driven by one sequential
    // process complete strictly in issue order, so a plain queue is enough
    // even across bypass/weight changes and backpressure stalls.
    //
    // Note: this intentionally does NOT re-sample input_axis.tdata in a
    // clocked always block, since that would race against send_val's
    // (blocking-assignment) driving of the very next sample on the same
    // clock edge that accepts the current one.
    // ------------------------------------------------------------------
    reg signed [DATA_WIDTH-1:0] expected_q [$];
    reg signed [DATA_WIDTH-1:0] model_x0 = 0;

    reg signed [DATA_WIDTH-1:0] exp_val;
    always @(posedge clk) begin
        if (!rst && output_axis.tvalid && output_axis.tready) begin
            exp_val = expected_q.pop_front();
            tb_checked += 1;
            if (exp_val !== $signed(output_axis.tdata)) begin
                tb_result = 0;
                $display("MISMATCH #%0d: expected=%0d got=%0d", tb_checked, exp_val, $signed(output_axis.tdata));
            end else begin
                $display("OK #%0d: got=%0d", tb_checked, $signed(output_axis.tdata));
            end
        end
    end

    // Note: intentionally not using axis_if's own send() task. It drives
    // tvalid/tdata with *blocking* assignments from an initial-block
    // process, which races against the DUT's posedge-triggered capture
    // when back-to-back sends resume on the very same edge that accepts
    // the previous beat (observed in practice, not just theoretical).
    // Nonblocking assignment here lands the update in the NBA region,
    // strictly after every Active-region read of the old value -- the
    // standard, race-free way to drive a synchronous input.
    task automatic send_val(input signed [DATA_WIDTH-1:0] v);
        begin
            expected_q.push_back(model(v, model_x0,
                $signed(weights[0]), $signed(weights[1]), $signed(weights[2]), $signed(weights[3]), bypass));
            model_x0 = v;
            tb_sent += 1;

            input_axis.tdata  <= v;
            input_axis.tvalid <= 1'b1;
            @(posedge clk);
            while (!input_axis.tready) @(posedge clk);
            input_axis.tvalid <= 1'b0;
        end
    endtask

    initial begin
        rst = 1;
        bypass = 0;
        weights[0] = 0; weights[1] = 0; weights[2] = 0; weights[3] = 0;
        input_axis.init();
        output_axis.tready = 1;

        #(CLK_PERIOD * 5);
        rst = 0;
        #(CLK_PERIOD * 2);

        $display("--- Starting Simulation ---");

        // --- Basic sweep across the input range with a fixed weight set ---
        weights[0] = to_q11(0.60);
        weights[1] = to_q11(-0.30);
        weights[2] = to_q11(0.20);
        weights[3] = to_q11(-0.15);

        send_val(to_qs(0.00));
        send_val(to_qs(0.50));
        send_val(to_qs(-0.50));
        send_val(to_qs(0.90));
        send_val(to_qs(-0.90));
        send_val(to_qs(0.10));
        send_val(to_qs(-0.10));
        send_val(to_qs(0.25));
        send_val(to_qs(-0.25));
        send_val(to_qs(0.75));
        send_val(to_qs(-0.75));

        // --- bypass: output must equal input unmodified ---
        bypass = 1;
        send_val(to_qs(0.42));
        send_val(to_qs(-0.42));
        bypass = 0;

        // --- saturation stress: extreme weights + near full-scale samples ---
        weights[0] = 12'sh7FF; // max positive Q1.11
        weights[1] = 12'sh7FF;
        weights[2] = 12'sh7FF;
        weights[3] = 12'sh7FF;
        send_val(to_qs(0.999));
        send_val(-(1 <<< (DATA_WIDTH - 1))); // most negative representable sample

        weights[0] = 12'sh800; // min (-1.0) Q1.11
        weights[1] = 12'sh800;
        weights[2] = 12'sh800;
        weights[3] = 12'sh800;
        send_val(to_qs(0.999));
        send_val(-(1 <<< (DATA_WIDTH - 1)));

        // --- backpressure: hold output_axis.tready low mid-burst ---
        weights[0] = to_q11(0.40);
        weights[1] = to_q11(0.10);
        weights[2] = to_q11(-0.20);
        weights[3] = to_q11(0.05);
        output_axis.tready = 0;
        fork
            begin
                send_val(to_qs(0.30));
                send_val(to_qs(-0.30));
                send_val(to_qs(0.60));
                send_val(to_qs(-0.60));
            end
            begin
                #(CLK_PERIOD * 20);
                output_axis.tready = 1;
            end
        join

        repeat (20) @(posedge clk);

        tb_result &= (tb_checked == tb_sent);
        tb_result &= (expected_q.size() == 0);

        if (tb_result) $display("Testbench Result: OK (%0d/%0d samples checked)", tb_checked, tb_sent);
        else            $display("Testbench Result: FAILED (%0d/%0d samples checked)", tb_checked, tb_sent);
        $display("--- End of Simulation ---");
        $stop;
    end

    initial begin
        $dumpfile("sim/waveforms/dpd/filter.vcd");
        $dumpvars(0, filter_tb);
    end

endmodule
