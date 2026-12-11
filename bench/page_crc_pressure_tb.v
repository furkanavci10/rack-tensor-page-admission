`timescale 1ns/1ps
module page_crc_pressure_tb;
    reg clk=0, accepted=0, end_seen=0, written=0, attempt=0;
    reg [2:0] fill_offset=0, write_offset=0;
    reg [63:0] data=0;
    reg [63:0] raw[0:7], bank0[0:255],bank1[0:255];
    reg [63:0] stored_data=0;
    reg read_port=0, read_valid=0, competing_read=0;
    reg [2:0] check_offset=0;
    integer last_check=-1, check_count=0;
    reg [7:0] receive_mask=0, persisted_mask=0;
    reg [31:0] published_crc=32'h80784b9b;
    reg [31:0] actual_crc;
    integer t=0,i,j,k,mode,last_input=-1,declared=-1,observed_write=-1,first_try=-1,second_try=-1;
    integer first_complete=-1,second_complete=-1;
    always #8.33 clk=~clk;
    always @(posedge clk) begin
        t=t+1;
        if(accepted) begin
            if(receive_mask[fill_offset]) $finish_and_return(2);
            receive_mask[fill_offset]=1;
            raw[fill_offset]=data;
            last_input=t;
        end
        if(end_seen) begin
            if(receive_mask!==8'hff) $finish_and_return(3);
            declared=t;
        end
        if(written) begin
            if(!receive_mask[write_offset] || persisted_mask[write_offset]) $finish_and_return(4);
            if(write_offset[0]) bank1[32+write_offset]=raw[write_offset] ^
                ((mode==2 && write_offset==5)?64'h8000:64'd0);
            else bank0[32+write_offset]=raw[write_offset];
            persisted_mask[write_offset]=1;
            observed_write=t;
        end
        if(attempt) begin
            if(first_try<0) begin first_try=t;first_complete=&persisted_mask;end
            else begin second_try=t;second_complete=&persisted_mask;end
        end
    end
    always @(posedge clk) begin
        read_valid<=read_port;
        if(read_port) begin
            if(competing_read || written) $finish_and_return(6);
            stored_data<=check_offset[0]?bank1[32+check_offset]:bank0[32+check_offset];
            check_count=check_count+1;
            last_check=t;
        end
    end
    initial begin
        if(!$value$plusargs("page_crc=%d",mode)) $finish_and_return(1);
        for(i=0;i<8;i=i+1) begin
            @(negedge clk);
            accepted=1;
            fill_offset=7-i;
            data=64'h1928417623350600 + (7-i);
            @(negedge clk);
            accepted=0;
            repeat(2) @(negedge clk);
        end
        end_seen=1;
        @(negedge clk);end_seen=0;attempt=1;
        @(negedge clk);attempt=0;
        for(i=0;i<8;i=i+1) begin
            write_offset=i; written=1;
            @(negedge clk);
        end
        written=0; attempt=1;
        @(negedge clk); attempt=0;
        actual_crc=32'hffffffff;
        for(i=0;i<8;i=i+1) begin
            if(i==2 || i==4 || i==6) begin
                competing_read=1;
                @(negedge clk);
                competing_read=0;
            end
            check_offset=i;
            read_port=1;
            @(posedge clk); #1;
            if(!read_valid) $finish_and_return(7);
            data=stored_data;
            for(j=0;j<8;j=j+1) begin
                actual_crc=actual_crc ^ {24'd0,data[j*8+:8]};
                for(k=0;k<8;k=k+1)
                    actual_crc=(actual_crc>>1)^(actual_crc[0]?32'hedb88320:0);
            end
            @(negedge clk);
            read_port=0;
        end
        actual_crc=~actual_crc;
        if(!(last_input<declared && declared<first_try && first_try<observed_write && observed_write<second_try) ||
            first_complete!=0 || second_complete!=1 || check_count!=8 ||
            (mode==1 ? actual_crc!==published_crc : actual_crc===published_crc))
            $finish_and_return(5);
        $display("fill proof source case=%0d last_in=%0d fill_end=%0d early_read=%0d last_physical_write=%0d later_read=%0d actual_port_reads=%0d last_check=%0d committed=%02x source_crc=%08x expected_crc=%08x",
            mode,last_input,declared,first_try,observed_write,second_try,check_count,last_check,persisted_mask,actual_crc,published_crc);
        $finish;
    end
endmodule
